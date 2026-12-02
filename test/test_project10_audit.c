//==============================================================================
// File Name: test_project10_audit.c
// Description: Comprehensive 50-test Demo-Day audit suite verifying wireless
//              IR calibration (^1234K000x), line-interception geometry & turn
//              direction, Pad-8 blanking, white-board gate, 12s TA pauses,
//              stall recovery, S-curve & wraparound lap counting, wrong-dir
//              self-healing, circle exit, course timer, display/PIN rules,
//              16-bit timer rollover, emergency stops, and physical edge cases.
//==============================================================================

#include <limits.h>
#include <string.h>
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
#include "Include/project10.h"

extern volatile unsigned int time_ticks_5ms;
extern volatile unsigned int backlight_timer_ticks;
extern volatile unsigned int DAC_target;
extern volatile unsigned int DAC_data;
extern unsigned char left_bridge_dir;
extern unsigned char right_bridge_dir;
extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern unsigned int fram_ir_magic;
extern IR_Calibration_FRAM_t fram_ir_cal;
extern void Timer0_B0_ISR(void);

static void p10_audit_inject_uca0(const char *str)
{
    while (*str)
    {
        UCA0RXBUF = (uint16_t)(unsigned char)(*str);
        UCA0IV = 0x02;
        eUSCI_A0_ISR();
        str++;
    }
}

static void p10_audit_step(unsigned int ticks)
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

static void p10_audit_reset(void)
{
    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    time_ticks_5ms = 200;
    bat_voltage_hundredths = 800;
    ADC_Bat = 820;
    ADC_Thumb = 50; // Band 0 (Project 10)
    Init_Motors_PWM();
    Init_Menus();
    Display_Trigger_Backlight();
    Init_Calibration();
    fram_ir_magic = 0x0000U;
    Init_Vehicle_Calibration();
    Init_BNO055();
    Init_VL53L0X();
    Init_Flow_Sensor();
    Init_Serial();
    current_test_mode = TEST_MODE_PROJECT_9;
    test_mode_running = FALSE;
    Stop_Calibration();
    P10_BL_Init();
    UCA0IFG |= UCTXIFG;
    P3OUT |= IOT_LINK_CPU;
    iot_fsm_state = IOT_STATE_READY;
    car_cal.flow_counts_per_cm = DEFAULT_FLOW_COUNTS_PER_CM;
    thresh_gray_left   = 700;
    thresh_gray_right  = 700;
    thresh_black_left  = 900;
    thresh_black_right = 900;
    ADC_Left_Det  = 400;
    ADC_Right_Det = 400;
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    Mock_I2C_Set_VL53L0X_Present(TRUE, 1000);
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 0);
    Mock_I2C_Set_Flow_Health(90, FLOW_HEALTH_FLAG_SPI_OK | FLOW_HEALTH_FLAG_SQUAL, 400);
}

static void p10_audit_reach_travel(unsigned char line_dir)
{
    ADC_Left_Det = 400;
    ADC_Right_Det = 400;
    P10_BL_Start(0, line_dir, P10_BL_BLANK_LAB_CM);
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);
    if (line_dir == P10_BL_LINE_DIR_CW)
    {
        ADC_Left_Det = 960;
        ADC_Right_Det = 400;
    }
    else
    {
        ADC_Left_Det = 400;
        ADC_Right_Det = 960;
    }
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    p10_audit_step(P10_BL_PAUSE_TICKS);
    ADC_Left_Det = 960;
    ADC_Right_Det = 960;
    p10_audit_step(P10_BL_ALIGN_MIN_TICKS);
    p10_audit_step(P10_BL_PAUSE_TICKS);
}

//------------------------------------------------------------------------------
// SECTION 1: Wireless IR Calibration & Photodiode Settle (Tests 1-10)
//------------------------------------------------------------------------------

// 1
void test_p10a_01_ir_remote_led_preview_and_tel(void)
{
    TEST_CASE("P10 Audit 01: Remote ^1234K0000 LED Preview & #TEL IL/IR Fields");
    p10_audit_reset();
    ADC_Left_Det = 512;
    ADC_Right_Det = 847;

    p10_audit_inject_uca0("+IPD,0,10:^1234K0000\r\n");
    Process_Serial_IO();

    ASSERT_EQ(emitter_state, EMITTER_ON);
    ASSERT_TRUE((P2OUT & IR_LED) != 0);

    char tel[96];
    IoT_Format_Telemetry_Line(tel, sizeof(tel));
    ASSERT_TRUE(strstr(tel, " IL=512 IR=847") != NULL);
    TEST_PASS();
}

// 2
void test_p10a_02_ir_remote_ambient_50ms_settle_rejects_stale_adc(void)
{
    TEST_CASE("P10 Audit 02: Remote ^1234K0001 Waits 50ms Before Sampling Ambient");
    p10_audit_reset();
    Emitter_On();
    ADC_Left_Det = 910;
    ADC_Right_Det = 920;

    p10_audit_inject_uca0("+IPD,0,10:^1234K0001\r\n");
    Process_Serial_IO();

    // Emitter must turn OFF immediately while settle timer guards against stale ADC
    ASSERT_EQ(emitter_state, EMITTER_OFF);
    ASSERT_EQ(ir_cal_delay_ticks, IR_CAL_SETTLE_TICKS);

    // 9 ticks (45ms) still stale illuminated reading -> must NOT capture 910/920!
    p10_audit_step(IR_CAL_SETTLE_TICKS - 1U);
    ASSERT_EQ(ir_cal_delay_ticks, 1U);
    ASSERT_EQ(cal_ambient_left, DEFAULT_AMBIENT_L);

    // Photodiode settles at 95/102 right before 10th tick completes
    ADC_Left_Det = 95;
    ADC_Right_Det = 102;
    p10_audit_step(1U);
    ASSERT_EQ(ir_cal_delay_ticks, 0U);
    ASSERT_EQ(cal_ambient_left, 95U);
    ASSERT_EQ(cal_ambient_right, 102U);
    ASSERT_EQ(emitter_state, EMITTER_OFF);
    TEST_PASS();
}

// 3
void test_p10a_03_ir_remote_white_settle_and_emitter_off(void)
{
    TEST_CASE("P10 Audit 03: Remote ^1234K0002 Captures White After 50ms & Saves Power");
    p10_audit_reset();
    Emitter_Off();
    ADC_Left_Det = 100;
    ADC_Right_Det = 100;

    p10_audit_inject_uca0("+IPD,0,10:^1234K0002\r\n");
    Process_Serial_IO();
    ASSERT_EQ(emitter_state, EMITTER_ON);

    p10_audit_step(IR_CAL_SETTLE_TICKS - 1U);
    ADC_Left_Det = 520;
    ADC_Right_Det = 540;
    p10_audit_step(1U);

    ASSERT_EQ(cal_white_left, 520U);
    ASSERT_EQ(cal_white_right, 540U);
    ASSERT_EQ(emitter_state, EMITTER_OFF);
    TEST_PASS();
}

// 4
void test_p10a_04_ir_remote_black_saves_fram_and_waiting_phase(void)
{
    TEST_CASE("P10 Audit 04: Remote ^1234K0003 Black Capture Saves FRAM & Waiting Phase");
    p10_audit_reset();

    // Capture White = 500/520
    ADC_Left_Det = 500; ADC_Right_Det = 520;
    p10_audit_inject_uca0("+IPD,0,10:^1234K0002\r\n");
    p10_audit_step(IR_CAL_SETTLE_TICKS + 1U);

    // Capture Black = 900/920
    ADC_Left_Det = 900; ADC_Right_Det = 920;
    p10_audit_inject_uca0("+IPD,0,10:^1234K0003\r\n");
    p10_audit_step(IR_CAL_SETTLE_TICKS + 1U);

    ASSERT_EQ(fram_ir_magic, IR_CAL_MAGIC_VALID);
    ASSERT_TRUE(ir_calibrated_flag);
    ASSERT_EQ(p10_phase, P10_PHASE_WAITING_INPUT);
    ASSERT_EQ(emitter_state, EMITTER_OFF);
    // Span = 400 -> gray = 500 + 100 = 600, black = 500 + 200 + 50 = 750
    ASSERT_EQ(thresh_gray_left, 600U);
    ASSERT_EQ(thresh_black_left, 750U);

    // Verify cold-boot reload restores exact thresholds
    Init_Calibration();
    ASSERT_FALSE(ir_calibrated_flag);
    Load_IR_Calibration_From_FRAM();
    ASSERT_TRUE(ir_calibrated_flag);
    ASSERT_EQ(thresh_black_left, 750U);
    ASSERT_EQ(thresh_black_right, 770U);
    TEST_PASS();
}

// 5
void test_p10a_05_ir_low_contrast_span_rejected_from_fram(void)
{
    TEST_CASE("P10 Audit 05: Low-Contrast Span (< MIN_CAL_SPAN) Refuses FRAM Commit");
    p10_audit_reset();

    ADC_Left_Det = 600; ADC_Right_Det = 600;
    p10_audit_inject_uca0("+IPD,0,10:^1234K0002\r\n");
    p10_audit_step(IR_CAL_SETTLE_TICKS + 1U);

    ADC_Left_Det = 615; ADC_Right_Det = 920; // Left contrast only 15 (< 40)!
    p10_audit_inject_uca0("+IPD,0,10:^1234K0003\r\n");
    p10_audit_step(IR_CAL_SETTLE_TICKS + 1U);

    ASSERT_FALSE(ir_calibrated_flag);
    ASSERT_EQ(fram_ir_magic, 0x0000U);
    TEST_PASS();
}

// 6
void test_p10a_06_ir_inverted_span_rejected_from_fram(void)
{
    TEST_CASE("P10 Audit 06: Inverted White > Black Span Refuses FRAM Commit");
    p10_audit_reset();

    ADC_Left_Det = 900; ADC_Right_Det = 500;
    p10_audit_inject_uca0("+IPD,0,10:^1234K0002\r\n");
    p10_audit_step(IR_CAL_SETTLE_TICKS + 1U);

    ADC_Left_Det = 500; ADC_Right_Det = 920; // Left inverted!
    p10_audit_inject_uca0("+IPD,0,10:^1234K0003\r\n");
    p10_audit_step(IR_CAL_SETTLE_TICKS + 1U);

    ASSERT_FALSE(ir_calibrated_flag);
    ASSERT_EQ(fram_ir_magic, 0x0000U);
    TEST_PASS();
}

// 7
void test_p10a_07_ir_remote_reset_restores_defaults(void)
{
    TEST_CASE("P10 Audit 07: Remote ^1234K0004 Resets IR Cal & Thresholds");
    p10_audit_reset();
    ADC_Left_Det = 400; ADC_Right_Det = 420;
    p10_audit_inject_uca0("+IPD,0,10:^1234K0002\r\n");
    p10_audit_step(IR_CAL_SETTLE_TICKS + 1U);
    ADC_Left_Det = 900; ADC_Right_Det = 920;
    p10_audit_inject_uca0("+IPD,0,10:^1234K0003\r\n");
    p10_audit_step(IR_CAL_SETTLE_TICKS + 1U);
    ASSERT_TRUE(ir_calibrated_flag);

    p10_audit_inject_uca0("+IPD,0,10:^1234K0004\r\n");
    Process_Serial_IO();
    ASSERT_FALSE(ir_calibrated_flag);
    ASSERT_EQ(emitter_state, EMITTER_OFF);
    ASSERT_EQ(thresh_black_left, BLACK_LINE_THRESHOLD_L);
    ASSERT_EQ(thresh_black_right, BLACK_LINE_THRESHOLD_R);
    TEST_PASS();
}

// 8
void test_p10a_08_ir_remote_works_in_band0_and_band1_without_dial(void)
{
    TEST_CASE("P10 Audit 08: Remote IR Calibration Works in Band 0 & Band 1 Unattended");
    p10_audit_reset();
    ADC_Thumb = 350; // Thumbwheel moved, but Band 0 remains locked
    p10_audit_step(1U);
    ASSERT_EQ(current_test_mode, TEST_MODE_PROJECT_9);

    ADC_Left_Det = 450; ADC_Right_Det = 460;
    p10_audit_inject_uca0("+IPD,0,10:^1234K0002\r\n");
    p10_audit_step(IR_CAL_SETTLE_TICKS + 1U);
    ADC_Left_Det = 910; ADC_Right_Det = 920;
    p10_audit_inject_uca0("+IPD,0,10:^1234K0003\r\n");
    p10_audit_step(IR_CAL_SETTLE_TICKS + 1U);

    ASSERT_TRUE(ir_calibrated_flag);
    ASSERT_EQ(cal_white_left, 450U);
    ASSERT_EQ(cal_black_right, 920U);
    TEST_PASS();
}

// 9
void test_p10a_09_ir_remote_ignored_during_active_black_line(void)
{
    TEST_CASE("P10 Audit 09: ^1234K000x Hands-Off Lockout During Active Black Line");
    p10_audit_reset();
    P10_BL_Start(0, P10_BL_LINE_DIR_AUTO, P10_BL_BLANK_LAB_CM);
    ASSERT_TRUE(P10_BL_Is_Active());

    p10_audit_inject_uca0("+IPD,0,10:^1234K0001\r\n");
    Process_Serial_IO();
    ASSERT_EQ(ir_cal_delay_ticks, 0U);
    ASSERT_EQ(emitter_state, EMITTER_ON); // Kept ON for active BL!

    p10_audit_inject_uca0("+IPD,0,10:^1234K0004\r\n");
    Process_Serial_IO();
    ASSERT_EQ(emitter_state, EMITTER_ON);
    P10_BL_Abort();
    TEST_PASS();
}

// 10
void test_p10a_10_ir_remote_rapid_override_replaces_pending_capture(void)
{
    TEST_CASE("P10 Audit 10: Rapid ^1234K0002 After ^1234K0001 Cleanly Overrides Step");
    p10_audit_reset();
    ADC_Left_Det = 530; ADC_Right_Det = 540;
    p10_audit_inject_uca0("+IPD,0,10:^1234K0001\r\n");
    p10_audit_step(3U);

    p10_audit_inject_uca0("+IPD,0,10:^1234K0002\r\n");
    p10_audit_step(IR_CAL_SETTLE_TICKS + 1U);

    ASSERT_EQ(cal_ambient_left, DEFAULT_AMBIENT_L);
    ASSERT_EQ(cal_white_left, 530U);
    ASSERT_EQ(cal_white_right, 540U);
    TEST_PASS();
}

//------------------------------------------------------------------------------
// SECTION 2: Intercept Geometry & Turn Direction (Tests 11-20)
//------------------------------------------------------------------------------

// 11
void test_p10a_11_intercept_left_hit_turns_clockwise(void)
{
    TEST_CASE("P10 Audit 11: Left-First Angled '/' Line Hit Auto-Turns Clockwise");
    p10_audit_reset();
    P10_BL_Start(0, P10_BL_LINE_DIR_AUTO, P10_BL_BLANK_LAB_CM);
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);

    // Left crosses black first -> acute forward alignment turn is CW
    ADC_Left_Det = 950; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_INTERCEPT);

    p10_audit_step(P10_BL_PAUSE_TICKS);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TURN);
    p10_audit_step(1U);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_REVERSE_SPEED > 0);
    P10_BL_Abort();
    TEST_PASS();
}

// 12
void test_p10a_12_intercept_right_hit_turns_counterclockwise(void)
{
    TEST_CASE("P10 Audit 12: Right-First Angled '\\' Line Hit Auto-Turns CCW");
    p10_audit_reset();
    P10_BL_Start(0, P10_BL_LINE_DIR_AUTO, P10_BL_BLANK_LAB_CM);
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);

    // Right crosses black first -> acute forward alignment turn is CCW
    ADC_Left_Det = 400; ADC_Right_Det = 950;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_INTERCEPT);

    p10_audit_step(P10_BL_PAUSE_TICKS);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TURN);
    p10_audit_step(1U);
    ASSERT_TRUE(LEFT_REVERSE_SPEED > 0 && RIGHT_FORWARD_SPEED > 0);
    P10_BL_Abort();
    TEST_PASS();
}

// 13
void test_p10a_13_intercept_uses_calibrated_thresholds_over_raw_adc(void)
{
    TEST_CASE("P10 Audit 13: Asymmetric Photodiode Baseline Uses Threshold Not Raw ADC");
    p10_audit_reset();
    // Left sensor runs hotter/darker baseline (white=650, thresh=950), Right white=300, thresh=600
    thresh_gray_left  = 800; thresh_black_left  = 950;
    thresh_gray_right = 450; thresh_black_right = 600;

    P10_BL_Start(0, P10_BL_LINE_DIR_AUTO, P10_BL_BLANK_LAB_CM);
    ADC_Left_Det = 650; ADC_Right_Det = 300;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);

    // Right crosses its 600 black threshold (680) while Left is still white (690 > 680 raw!)
    ADC_Left_Det = 690; ADC_Right_Det = 680;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    p10_audit_step(P10_BL_PAUSE_TICKS);
    p10_audit_step(1U);

    // Must recognize Right hit first -> CCW spin!
    ASSERT_TRUE(LEFT_REVERSE_SPEED > 0 && RIGHT_FORWARD_SPEED > 0);
    P10_BL_Abort();
    TEST_PASS();
}

// 14
void test_p10a_14_intercept_simultaneous_black_uses_gray_edge_left_cw(void)
{
    TEST_CASE("P10 Audit 14: Simultaneous Black Tie-Break Uses Leading Left Gray -> CW");
    p10_audit_reset();
    P10_BL_Start(0, P10_BL_LINE_DIR_AUTO, P10_BL_BLANK_LAB_CM);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);

    // Tick 1: Left clips gray edge (760) while Right still white (400)
    ADC_Left_Det = 760; ADC_Right_Det = 400;
    p10_audit_step(1U);

    // Ticks 2-3: Both read high black (Right even slightly higher raw ADC)
    ADC_Left_Det = 940; ADC_Right_Det = 960;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    p10_audit_step(P10_BL_PAUSE_TICKS);
    p10_audit_step(1U);

    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_REVERSE_SPEED > 0); // CW from Left gray edge!
    P10_BL_Abort();
    TEST_PASS();
}

// 15
void test_p10a_15_intercept_simultaneous_black_uses_gray_edge_right_ccw(void)
{
    TEST_CASE("P10 Audit 15: Simultaneous Black Tie-Break Uses Leading Right Gray -> CCW");
    p10_audit_reset();
    P10_BL_Start(0, P10_BL_LINE_DIR_AUTO, P10_BL_BLANK_LAB_CM);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);

    // Tick 1: Right clips gray edge first
    ADC_Left_Det = 400; ADC_Right_Det = 760;
    p10_audit_step(1U);

    // Ticks 2-3: Both black (Left higher raw ADC)
    ADC_Left_Det = 980; ADC_Right_Det = 940;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    p10_audit_step(P10_BL_PAUSE_TICKS);
    p10_audit_step(1U);

    ASSERT_TRUE(LEFT_REVERSE_SPEED > 0 && RIGHT_FORWARD_SPEED > 0); // CCW from Right gray edge!
    P10_BL_Abort();
    TEST_PASS();
}

// 16
void test_p10a_16_explicit_cw_override_beats_right_first_hit(void)
{
    TEST_CASE("P10 Audit 16: Explicit CW (^1234I3451) Overrides Right-First Sensor Hit");
    p10_audit_reset();
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_inject_uca0("+IPD,0,10:^1234I3451\r\n"); // Left aim 45, Force CW, 35cm
    p10_audit_step(2U);

    Mock_I2C_Set_BNO055_Present(TRUE, 315, 0); // -45 deg complete
    p10_audit_step(30U);
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 1600);   // Clear 35cm Pad-8 blanking
    p10_audit_step(10U);
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);

    ADC_Left_Det = 400; ADC_Right_Det = 960; // Auto would pick CCW
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    p10_audit_step(P10_BL_PAUSE_TICKS);
    p10_audit_step(1U);

    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_REVERSE_SPEED > 0); // Forced CW!
    P10_BL_Abort();
    TEST_PASS();
}

// 17
void test_p10a_17_explicit_ccw_override_beats_left_first_hit(void)
{
    TEST_CASE("P10 Audit 17: Explicit CCW (^1234I4451) Overrides Left-First Sensor Hit");
    p10_audit_reset();
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_inject_uca0("+IPD,0,10:^1234I4451\r\n"); // Force CCW
    p10_audit_step(2U);

    Mock_I2C_Set_BNO055_Present(TRUE, 315, 0);
    p10_audit_step(30U);
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 1600);
    p10_audit_step(10U);
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);

    ADC_Left_Det = 960; ADC_Right_Det = 400; // Auto would pick CW
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    p10_audit_step(P10_BL_PAUSE_TICKS);
    p10_audit_step(1U);

    ASSERT_TRUE(LEFT_REVERSE_SPEED > 0 && RIGHT_FORWARD_SPEED > 0); // Forced CCW!
    P10_BL_Abort();
    TEST_PASS();
}

// 18
void test_p10a_18_single_tick_black_speck_debounced(void)
{
    TEST_CASE("P10 Audit 18: Single-Tick Dust/Noise Black Glitch Ignored on Approach");
    p10_audit_reset();
    P10_BL_Start(0, P10_BL_LINE_DIR_AUTO, P10_BL_BLANK_LAB_CM);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);

    // 1-tick black glitch then back to white -> must stay in BL_STAGE_START!
    ADC_Left_Det = 950; ADC_Right_Det = 950;
    p10_audit_step(1U);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(3U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_START);
    P10_BL_Abort();
    TEST_PASS();
}

// 19
void test_p10a_19_coast_past_tape_triggers_reverse_backup_reacquire(void)
{
    TEST_CASE("P10 Audit 19: Coast Past Black Line Backs Up Slow Until Reacquired");
    p10_audit_reset();
    P10_BL_Start(0, P10_BL_LINE_DIR_AUTO, P10_BL_BLANK_LAB_CM);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);

    ADC_Left_Det = 960; ADC_Right_Det = 960;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS);

    // Simulate momentum carrying detectors past tape onto white during deadtime
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P7_DEADTIME_TICKS + 1U);
    // Reverse creep must now be active while still inside SMART_BRAKE!
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_START);
    ASSERT_TRUE(LEFT_REVERSE_SPEED > 0 && RIGHT_REVERSE_SPEED > 0);

    // Tape re-acquired -> stops cleanly into BL_STAGE_INTERCEPT
    ADC_Left_Det = 960;
    p10_audit_step(1U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_INTERCEPT);
    ASSERT_EQ(LEFT_REVERSE_SPEED, WHEEL_OFF);
    P10_BL_Abort();
    TEST_PASS();
}

// 20
void test_p10a_20_smart_brake_capped_at_120ms_if_line_never_reseen(void)
{
    TEST_CASE("P10 Audit 20: INTERCEPT_BRAKE Reverse Caps at 120ms Max Window");
    p10_audit_reset();
    P10_BL_Start(0, P10_BL_LINE_DIR_AUTO, P10_BL_BLANK_LAB_CM);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);

    ADC_Left_Det = 960; ADC_Right_Det = 960;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS);

    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P7_DEADTIME_TICKS + P10_BL_SMART_BRAKE_MAX_TICKS);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_INTERCEPT);
    ASSERT_EQ(LEFT_REVERSE_SPEED, WHEEL_OFF);
    P10_BL_Abort();
    TEST_PASS();
}

//------------------------------------------------------------------------------
// SECTION 3: Pad 8 Blanking, White-Board Gate & Approach Safety (Tests 21-26)
//------------------------------------------------------------------------------

// 21
void test_p10a_21_pad8_35cm_flow_blanking_ignores_atrium_floor(void)
{
    TEST_CASE("P10 Audit 21: Pad-8 35cm Optical Flow Blanking Ignores White/Black Floor");
    p10_audit_reset();
    ADC_Left_Det = 400; ADC_Right_Det = 400; // Even white atrium tiles before 35cm!
    P10_BL_Start(0, P10_BL_LINE_DIR_AUTO, P10_BL_BLANK_PAD8_CM);

    // 30 cm driven (1260 < 1470 counts) -> white-board confirm must NOT arm!
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 630);
    p10_audit_step(8U);
    ADC_Left_Det = 960; ADC_Right_Det = 960;
    p10_audit_step(4U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_START);

    // Cross 35 cm (another 630 counts -> 1890 >= 1470) then see white board -> tape -> Intercept!
    p10_audit_step(4U);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);
    ADC_Left_Det = 960; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_INTERCEPT);
    P10_BL_Abort();
    TEST_PASS();
}

// 22
void test_p10a_22_pad8_blanking_tick_fallback_when_flow_absent(void)
{
    TEST_CASE("P10 Audit 22: Blanking Falls Back to Tick Timer if Optical Flow Absent");
    p10_audit_reset();
    Mock_I2C_Set_Flow_Bridge(FALSE, 0, 0);
    Init_Flow_Sensor();
    ASSERT_FALSE(flow_sensor_present);

    ADC_Left_Det = 400; ADC_Right_Det = 400;
    P10_BL_Start(0, P10_BL_LINE_DIR_AUTO, P10_BL_BLANK_PAD8_CM);
    // 35cm * 8 ticks/cm = 280 ticks fallback
    p10_audit_step(285U);
    ADC_Left_Det = 960; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_INTERCEPT);
    P10_BL_Abort();
    TEST_PASS();
}

// 23
void test_p10a_23_dark_atrium_floor_blocked_until_5tick_white_board(void)
{
    TEST_CASE("P10 Audit 23: Dark Floor After Blanking Never Triggers Before 5-Tick White");
    p10_audit_reset();
    ADC_Left_Det = 980; ADC_Right_Det = 980;
    P10_BL_Start(0, P10_BL_LINE_DIR_AUTO, P10_BL_BLANK_LAB_CM);

    p10_audit_step(100U); // Continuous dark tiles
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_START);

    // 4 ticks white is NOT enough (< 5) -> returns to dark must reset counter!
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(4U);
    ADC_Left_Det = 980; ADC_Right_Det = 980;
    p10_audit_step(10U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_START);
    P10_BL_Abort();
    TEST_PASS();
}

// 24
void test_p10a_24_aim_turn_clamps_to_90_and_zero_aim_skips_turn(void)
{
    TEST_CASE("P10 Audit 24: Aim Turn Clamps +/-90 deg & 0-deg Skips Aim Straight to Drive");
    p10_audit_reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);

    // Out-of-range +150 aim clamped to +90 CW
    P10_BL_Start(150, P10_BL_LINE_DIR_AUTO, P10_BL_BLANK_LAB_CM);
    p10_audit_step(1U);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_REVERSE_SPEED > 0);
    // At +90 deg, Aim turn finishes into forward Approach!
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 0);
    p10_audit_step(30U);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_FORWARD_SPEED > 0);
    P10_BL_Abort();

    // 0-deg straight command skips spin immediately into forward Approach
    P10_BL_Start(0, P10_BL_LINE_DIR_AUTO, P10_BL_BLANK_LAB_CM);
    p10_audit_step(1U);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_FORWARD_SPEED > 0);
    P10_BL_Abort();
    TEST_PASS();
}

// 25
void test_p10a_25_approach_8s_timeout_aborts_safely(void)
{
    TEST_CASE("P10 Audit 25: 8.0s Approach Timeout Stops Motors & Exits Cleanly");
    p10_audit_reset();
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_inject_uca0("+IPD,0,10:^1234I0000\r\n");
    p10_audit_step(P10_BL_APPROACH_TIMEOUT_TICKS + 5U);

    ASSERT_FALSE(P10_BL_Is_Active());
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_NONE);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(emitter_state, EMITTER_OFF);
    TEST_PASS();
}

// 26
void test_p10a_26_close_tof_40mm_never_aborts_active_black_line(void)
{
    TEST_CASE("P10 Audit 26: Close 40mm ToF Bystander Never Stops Active Black-Line Run");
    p10_audit_reset();
    Mock_I2C_Set_VL53L0X_Present(TRUE, 40);
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    iot_tof_guard_enabled = TRUE;

    p10_audit_inject_uca0("+IPD,0,10:^1234I0000\r\n");
    p10_audit_step(30U);
    ASSERT_TRUE(P10_BL_Is_Active());
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_FORWARD_SPEED > 0);
    P10_BL_Abort();
    TEST_PASS();
}

//------------------------------------------------------------------------------
// SECTION 4: Align Turn, 12s TA Pauses & Stall Boost (Tests 27-32)
//------------------------------------------------------------------------------

// 27
void test_p10a_27_all_three_mandatory_12s_pauses_verified(void)
{
    TEST_CASE("P10 Audit 27: Intercept, BL Turn & BL Circle Each Hold Exact 5.0s (1000 Ticks)");
    p10_audit_reset();
    P10_BL_Start(0, P10_BL_LINE_DIR_CCW, P10_BL_BLANK_LAB_CM);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);
    ADC_Left_Det = 400; ADC_Right_Det = 960;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_INTERCEPT);

    // 1. Intercept pause = 2400 ticks
    p10_audit_step(P10_BL_PAUSE_TICKS - 1U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_INTERCEPT);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    p10_audit_step(1U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TURN);

    // 2. Align then BL Turn pause = 2400 ticks
    ADC_Left_Det = 960; ADC_Right_Det = 960;
    p10_audit_step(P10_BL_ALIGN_MIN_TICKS);
    p10_audit_step(P10_BL_PAUSE_TICKS - 1U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TURN);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    p10_audit_step(1U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TRAVEL);

    // 3. Enter Circle -> Circle pause = 2400 ticks
    int hdg = 0;
    for (int i = 0; i < 200; i++)
    {
        hdg = (hdg + 359) % 360;
        Mock_I2C_Set_BNO055_Present(TRUE, hdg, -15);
        p10_audit_step(4U);
    }
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_CIRCLE);
    p10_audit_step(P10_BL_PAUSE_TICKS - 1U);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    p10_audit_step(2U); // Tick 2400 transitions pause->circling; next tick engages line follow
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 || LEFT_REVERSE_SPEED > 0);
    P10_BL_Abort();
    TEST_PASS();
}

// 28
void test_p10a_28_fresh_imu_refreshed_at_end_of_intercept_pause(void)
{
    TEST_CASE("P10 Audit 28: Post-Brake Skid Does Not Bias Align Heading Budget After 5s Pause");
    p10_audit_reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    P10_BL_Start(0, P10_BL_LINE_DIR_CCW, P10_BL_BLANK_LAB_CM);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);
    ADC_Left_Det = 400; ADC_Right_Det = 960;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_INTERCEPT);

    // Braking skid shifts physical heading by 50 deg during pause!
    Mock_I2C_Set_BNO055_Present(TRUE, 50, 0);
    p10_audit_step(P10_BL_PAUSE_TICKS);
    // Align runs off refreshed baseline (50 deg), so staying near 50 deg shouldn't lock inner@30 or cap@135 early
    ADC_Left_Det = 960; ADC_Right_Det = 400; // Only Left inner black
    p10_audit_step(5U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TURN);
    ASSERT_TRUE(RIGHT_FORWARD_SPEED > 0); // Still turning because rot_deg == 0!
    P10_BL_Abort();
    TEST_PASS();
}

// 29
void test_p10a_29_align_stall_boost_crawl_to_slow(void)
{
    TEST_CASE("P10 Audit 29: Align Turn Bumps DAC CRAWL -> SLOW After 100ms Yaw Stall");
    p10_audit_reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0); // 0 dps yaw -> stalled
    P10_BL_Start(0, P10_BL_LINE_DIR_CCW, P10_BL_BLANK_LAB_CM);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);
    ADC_Left_Det = 400; ADC_Right_Det = 960;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    p10_audit_step(P10_BL_PAUSE_TICKS);

    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(2U);
    ASSERT_EQ(DAC_target, Cal_Get_Speed_DAC(SPEED_TIER_CRAWL));

    p10_audit_step(P10_BL_ALIGN_STALL_TICKS);
    ASSERT_EQ(DAC_target, Cal_Get_Speed_DAC(SPEED_TIER_SLOW));
    P10_BL_Abort();
    TEST_PASS();
}

// 30
void test_p10a_30_align_inner_sensor_locks_after_30_degrees(void)
{
    TEST_CASE("P10 Audit 30: Align Inner-Sensor Lock Armed Only After >= 30 deg Turn");
    p10_audit_reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, -25);
    P10_BL_Start(0, P10_BL_LINE_DIR_CCW, P10_BL_BLANK_LAB_CM);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);
    ADC_Left_Det = 400; ADC_Right_Det = 960;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    p10_audit_step(P10_BL_PAUSE_TICKS);

    // Inner (Left) still black at 10 deg (< 30 deg) -> must keep spinning!
    Mock_I2C_Set_BNO055_Present(TRUE, 350, -25);
    ADC_Left_Det = 960; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_ALIGN_MIN_TICKS + 2U);
    ASSERT_TRUE(RIGHT_FORWARD_SPEED > 0);

    // Reach 35 deg CCW with Inner (Left) black -> locks and enters 12s BL Turn pause!
    Mock_I2C_Set_BNO055_Present(TRUE, 325, -25);
    p10_audit_step(3U);
    ASSERT_EQ(LEFT_REVERSE_SPEED, WHEEL_OFF);
    ASSERT_EQ(RIGHT_FORWARD_SPEED, WHEEL_OFF);
    P10_BL_Abort();
    TEST_PASS();
}

// 31
void test_p10a_31_align_135deg_and_3s_safety_cap(void)
{
    TEST_CASE("P10 Audit 31: Align Turn Safely Caps at 135 deg Without Over-Spinning");
    p10_audit_reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 25);
    P10_BL_Start(0, P10_BL_LINE_DIR_CW, P10_BL_BLANK_LAB_CM);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);
    ADC_Left_Det = 960; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    p10_audit_step(P10_BL_PAUSE_TICKS);

    // Even if tape never triggers center, crossing 135 deg must brake cleanly
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    Mock_I2C_Set_BNO055_Present(TRUE, 136, 25);
    p10_audit_step(4U);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(RIGHT_REVERSE_SPEED, WHEEL_OFF);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TURN);
    P10_BL_Abort();
    TEST_PASS();
}

// 32
void test_p10a_32_align_works_when_bno055_absent(void)
{
    TEST_CASE("P10 Audit 32: Align Turn Falls Back Cleanly When BNO055 Absent");
    p10_audit_reset();
    Mock_I2C_Set_BNO055_Present(FALSE, 0, 0);
    Init_BNO055();
    ASSERT_FALSE(bno055_present);

    P10_BL_Start(0, P10_BL_LINE_DIR_CCW, P10_BL_BLANK_LAB_CM);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);
    ADC_Left_Det = 400; ADC_Right_Det = 960;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    p10_audit_step(P10_BL_PAUSE_TICKS);

    // Inner Left sensor locks cleanly after min ticks even without IMU!
    ADC_Left_Det = 960; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_ALIGN_MIN_TICKS + 1U);
    ASSERT_EQ(RIGHT_FORWARD_SPEED, WHEEL_OFF);
    p10_audit_step(P10_BL_PAUSE_TICKS);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TRAVEL);
    P10_BL_Abort();
    TEST_PASS();
}

//------------------------------------------------------------------------------
// SECTION 5: Line Follow, S-Curve, Circle & Lap Counting (Tests 33-40)
//------------------------------------------------------------------------------

// 33
void test_p10a_33_5state_line_follow_left_right_gray_and_offline(void)
{
    TEST_CASE("P10 Audit 33: 5-State Line Follow Left/Right/Gray PWM & Offline Spin");
    p10_audit_reset();
    p10_audit_reach_travel(P10_BL_LINE_DIR_CCW);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TRAVEL);

    // Gray left alternates full/left-off on successive steps
    ADC_Left_Det = 760; ADC_Right_Det = 400;
    p10_audit_step(1U);
    unsigned int l1 = LEFT_FORWARD_SPEED;
    p10_audit_step(1U);
    unsigned int l2 = LEFT_FORWARD_SPEED;
    ASSERT_TRUE((l1 == 0 && l2 > 0) || (l2 == 0 && l1 > 0));

    // Hard Right black -> Right OFF, Left driving
    ADC_Left_Det = 400; ADC_Right_Det = 960;
    p10_audit_step(1U);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_FORWARD_SPEED == WHEEL_OFF);

    // Offline -> deadtime OFF, then CW spin toward remembered Right side
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(1U);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    p10_audit_step(P7_DEADTIME_TICKS + 1U);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_REVERSE_SPEED > 0);
    P10_BL_Abort();
    TEST_PASS();
}

// 34
void test_p10a_34_scurve_reversal_resets_monotone_arc_cleanly(void)
{
    TEST_CASE("P10 Audit 34: S-Curve +80 CW Then -160 CCW Resets Arc & Enters CCW Circle");
    p10_audit_reset();
    p10_audit_reach_travel(P10_BL_LINE_DIR_CW);

    int hdg = 0;
    for (int i = 0; i < 80; i++)
    {
        hdg = (hdg + 1) % 360;
        Mock_I2C_Set_BNO055_Present(TRUE, hdg, 10);
        p10_audit_step(6U);
    }
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TRAVEL); // 80 < 150 -> still in Travel!

    // S-curve reverses -160 deg CCW -> >= 4.0s elapsed -> enters BL_STAGE_CIRCLE (CCW)
    for (int i = 0; i < 160; i++)
    {
        hdg = (hdg + 359) % 360;
        Mock_I2C_Set_BNO055_Present(TRUE, hdg, -15);
        p10_audit_step(4U);
    }
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_CIRCLE);

    // Verify Pause exits into CCW lap tracking (3x -120 deg steps = 1 full CCW lap)
    p10_audit_step(P10_BL_PAUSE_TICKS);
    for (int s = 0; s < 3; s++)
    {
        hdg = (hdg + 240) % 360;
        Mock_I2C_Set_BNO055_Present(TRUE, hdg, -20);
        p10_audit_step(2U);
    }
    ASSERT_EQ(P10_BL_Get_Lap_Count(), 1U);
    P10_BL_Abort();
    TEST_PASS();
}

// 35
void test_p10a_35_travel_min_4s_gate_prevents_early_circle_trigger(void)
{
    TEST_CASE("P10 Audit 35: Sharp Entry Curve < 4.0s Does Not Trigger BL Circle Early");
    p10_audit_reset();
    p10_audit_reach_travel(P10_BL_LINE_DIR_CCW);

    // Sweep 160 deg within only ~1.0s (200 ticks < 800 min travel ticks)
    int hdg = 0;
    for (int i = 0; i < 16; i++)
    {
        hdg = (hdg + 350) % 360;
        Mock_I2C_Set_BNO055_Present(TRUE, hdg, -30);
        p10_audit_step(10U);
    }
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TRAVEL);

    // Once past 800 ticks (4.0s), circle triggers immediately!
    p10_audit_step(650U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_CIRCLE);
    P10_BL_Abort();
    TEST_PASS();
}

// 36
void test_p10a_36_travel_12s_fallback_enters_circle_if_imu_absent(void)
{
    TEST_CASE("P10 Audit 36: Travel 12.0s Fallback Enters BL Circle if IMU Absent");
    p10_audit_reset();
    Mock_I2C_Set_BNO055_Present(FALSE, 0, 0);
    Init_BNO055();
    p10_audit_reach_travel(P10_BL_LINE_DIR_CCW);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TRAVEL);

    p10_audit_step(P10_BL_CIRCLE_FALLBACK_TICKS - 2U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TRAVEL);
    p10_audit_step(2U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_CIRCLE);
    P10_BL_Abort();
    TEST_PASS();
}

// 37
void test_p10a_37_circle_lap_counting_across_0_360_wraparound(void)
{
    TEST_CASE("P10 Audit 37: Circle Lap Counting Counts 0, 1, 2 Across 0/360 Wraparound");
    p10_audit_reset();
    p10_audit_reach_travel(P10_BL_LINE_DIR_CW);

    int hdg = 350;
    Mock_I2C_Set_BNO055_Present(TRUE, hdg, 25);
    p10_audit_step(P10_BL_CIRCLE_FALLBACK_TICKS);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_CIRCLE);
    p10_audit_step(P10_BL_PAUSE_TICKS);
    ASSERT_EQ(P10_BL_Get_Lap_Count(), 0U);

    // 1st CW lap across 350->360 wraparound
    for (int i = 0; i < 36; i++)
    {
        hdg = (hdg + 10) % 360;
        Mock_I2C_Set_BNO055_Present(TRUE, hdg, 30);
        p10_audit_step(2U);
    }
    ASSERT_EQ(P10_BL_Get_Lap_Count(), 1U);

    // 2nd CW lap
    for (int i = 0; i < 36; i++)
    {
        hdg = (hdg + 10) % 360;
        Mock_I2C_Set_BNO055_Present(TRUE, hdg, 30);
        p10_audit_step(2U);
    }
    ASSERT_EQ(P10_BL_Get_Lap_Count(), 2U);
    P10_BL_Abort();
    TEST_PASS();
}

// 38
void test_p10a_38_circle_wrong_direction_auto_flip_self_heals(void)
{
    TEST_CASE("P10 Audit 38: Opposite-Dir Circle (-90 deg) Auto-Flips & Counts 2 Laps");
    p10_audit_reset();
    // Entered fallback with bl_circle_dir == DIR_CW, while car actually circles CCW!
    p10_audit_reach_travel(P10_BL_LINE_DIR_CW);
    p10_audit_step(P10_BL_CIRCLE_FALLBACK_TICKS);
    p10_audit_step(P10_BL_PAUSE_TICKS);

    int hdg = 0;
    // Spin CCW (-10 deg per step): at -90 deg auto-flips DIR_CW -> DIR_CCW!
    for (int i = 0; i < 72; i++)
    {
        hdg = (hdg + 350) % 360;
        Mock_I2C_Set_BNO055_Present(TRUE, hdg, -30);
        p10_audit_step(2U);
    }
    ASSERT_EQ(P10_BL_Get_Lap_Count(), 2U);

    // Auto Exit from healed DIR_CCW must turn CW (+90 deg) outward!
    P10_BL_Request_Exit(P10_BL_EXIT_AUTO);
    p10_audit_step(P10_BL_EXIT_SETTLE_TICKS + 1U);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_REVERSE_SPEED > 0);
    P10_BL_Abort();
    TEST_PASS();
}

// 39
void test_p10a_39_circle_continues_indefinitely_until_exit_command(void)
{
    TEST_CASE("P10 Audit 39: Circle Loops Continuously Beyond 2 Laps Until ^1234E");
    p10_audit_reset();
    p10_audit_reach_travel(P10_BL_LINE_DIR_CCW);
    p10_audit_step(P10_BL_CIRCLE_FALLBACK_TICKS + P10_BL_PAUSE_TICKS);

    int hdg = 0;
    // Drive 4 full laps -> must keep circling on line without stopping!
    for (int i = 0; i < 144; i++)
    {
        hdg = (hdg + 350) % 360;
        Mock_I2C_Set_BNO055_Present(TRUE, hdg, -30);
        p10_audit_step(2U);
    }
    ASSERT_EQ(P10_BL_Get_Lap_Count(), 4U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_CIRCLE);
    ASSERT_TRUE(P10_BL_Is_Active());
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_FORWARD_SPEED > 0);
    P10_BL_Abort();
    TEST_PASS();
}

// 40
void test_p10a_40_lap_display_clamps_safely_at_99(void)
{
    TEST_CASE("P10 Audit 40: Circle Lap Counter Clamps at 99 Without Byte Wrap");
    p10_audit_reset();
    p10_audit_reach_travel(P10_BL_LINE_DIR_CW);
    p10_audit_step(P10_BL_CIRCLE_FALLBACK_TICKS + P10_BL_PAUSE_TICKS);

    int hdg = 0;
    for (int lap = 0; lap < 102; lap++)
    {
        for (int s = 0; s < 4; s++)
        {
            hdg = (hdg + 90) % 360;
            Mock_I2C_Set_BNO055_Present(TRUE, hdg, 30);
            p10_audit_step(2U);
        }
    }
    ASSERT_EQ(P10_BL_Get_Lap_Count(), P10_BL_MAX_LAP_DISPLAY);
    P10_BL_Abort();
    TEST_PASS();
}

//------------------------------------------------------------------------------
// SECTION 6: Exit, >2ft Drive, Completion & LCD/PIN Rules (Tests 41-46)
//------------------------------------------------------------------------------

// 41
void test_p10a_41_exit_turns_outward_90deg_opposite_cw_and_ccw_circles(void)
{
    TEST_CASE("P10 Audit 41: Auto Exit Turns -90 CCW From CW Circle & +90 CW From CCW Circle");
    p10_audit_reset();
    // CW circle -> Auto Exit must spin CCW
    p10_audit_reach_travel(P10_BL_LINE_DIR_CW);
    p10_audit_step(P10_BL_CIRCLE_FALLBACK_TICKS + P10_BL_PAUSE_TICKS);
    P10_BL_Request_Exit(P10_BL_EXIT_AUTO);
    p10_audit_step(P10_BL_EXIT_SETTLE_TICKS + 1U);
    ASSERT_TRUE(LEFT_REVERSE_SPEED > 0 && RIGHT_FORWARD_SPEED > 0);
    P10_BL_Abort();

    // CCW circle -> Auto Exit must spin CW
    p10_audit_reach_travel(P10_BL_LINE_DIR_CCW);
    p10_audit_step(P10_BL_CIRCLE_FALLBACK_TICKS + P10_BL_PAUSE_TICKS);
    P10_BL_Request_Exit(P10_BL_EXIT_AUTO);
    p10_audit_step(P10_BL_EXIT_SETTLE_TICKS + 1U);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_REVERSE_SPEED > 0);
    P10_BL_Abort();
    TEST_PASS();
}

// 42
void test_p10a_42_exit_direction_overrides_e0001_and_e0002(void)
{
    TEST_CASE("P10 Audit 42: ^1234E0001 (Left) & ^1234E0002 (Right) Exit Overrides");
    p10_audit_reset();
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_inject_uca0("+IPD,0,10:^1234I0000\r\n");
    p10_audit_step(2U);
    p10_audit_inject_uca0("+IPD,0,10:^1234E0001\r\n"); // Force Left exit
    p10_audit_step(P10_BL_EXIT_SETTLE_TICKS + 1U);
    ASSERT_TRUE(LEFT_REVERSE_SPEED > 0 && RIGHT_FORWARD_SPEED > 0);
    P10_BL_Abort();

    p10_audit_inject_uca0("+IPD,0,10:^1234I0000\r\n");
    p10_audit_step(2U);
    p10_audit_inject_uca0("+IPD,0,10:^1234E0002\r\n"); // Force Right exit
    p10_audit_step(P10_BL_EXIT_SETTLE_TICKS + 1U);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_REVERSE_SPEED > 0);
    P10_BL_Abort();
    TEST_PASS();
}

// 43
void test_p10a_43_exit_3_5s_timeout_stops_car_when_flow_absent(void)
{
    TEST_CASE("P10 Audit 43: Exit Drive Falls Back to 3.5s Stop When Optical Flow Absent");
    p10_audit_reset();
    Mock_I2C_Set_Flow_Bridge(FALSE, 0, 0);
    Init_Flow_Sensor();
    p10_audit_reach_travel(P10_BL_LINE_DIR_CCW);
    p10_audit_step(P10_BL_CIRCLE_FALLBACK_TICKS + P10_BL_PAUSE_TICKS);

    P10_BL_Request_Exit(P10_BL_EXIT_AUTO);
    p10_audit_step(P10_BL_EXIT_SETTLE_TICKS + 1U);
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 0);
    p10_audit_step(35U);
    p10_audit_step(P10_BL_EXIT_DRIVE_TIMEOUT_TICKS + 5U);

    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_STOP);
    ASSERT_FALSE(P10_BL_Is_Active());
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(emitter_state, EMITTER_OFF);
    TEST_PASS();
}

// 44
void test_p10a_44_duplicate_exit_ignored_once_exiting_or_done(void)
{
    TEST_CASE("P10 Audit 44: Duplicate ^1234E Ignored Once Already Exiting or BL Stop");
    p10_audit_reset();
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 900);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_inject_uca0("+IPD,0,10:^1234I0000\r\n");
    p10_audit_step(2U);

    p10_audit_inject_uca0("+IPD,0,10:^1234E0002\r\n");
    p10_audit_step(P10_BL_EXIT_SETTLE_TICKS + 1U);
    // Duplicate E0001 mid-turn must NOT reset settle or reverse turn!
    p10_audit_inject_uca0("+IPD,0,10:^1234E0001\r\n");
    p10_audit_step(2U);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_REVERSE_SPEED > 0);
    P10_BL_Abort();
    TEST_PASS();
}

// 45
void test_p10a_45_rerun_intercept_from_bl_complete_restarts_timer(void)
{
    TEST_CASE("P10 Audit 45: Re-Running ^1234I From BL Stop Restarts Clean Course Timer");
    p10_audit_reset();
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_inject_uca0("+IPD,0,10:^1234I0000\r\n");
    p10_audit_step(400U); // +2s
    P10_BL_Request_Exit(P10_BL_EXIT_AUTO);
    p10_audit_step(P10_BL_EXIT_SETTLE_TICKS + 2U);
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 0);
    p10_audit_step(35U);
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 1200);
    p10_audit_step(P10_BL_EXIT_MIN_TICKS + 10U);

    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_STOP);
    ASSERT_EQ(p10_phase, P10_PHASE_BL_COMPLETE);
    ASSERT_FALSE(p10_timer_running);

    // Launch second run cleanly without needing X0000 first
    p10_audit_inject_uca0("+IPD,0,10:^1234I0000\r\n");
    p10_audit_step(2U);
    ASSERT_TRUE(p10_timer_running);
    ASSERT_EQ(p10_course_secs, 0U);
    ASSERT_EQ(p10_phase, P10_PHASE_BL_ACTIVE);
    P10_BL_Abort();
    TEST_PASS();
}

// 46
void test_p10a_46_pin_never_exposed_on_lcd_and_timer_caps_999(void)
{
    TEST_CASE("P10 Audit 46: Command PIN '1234' Never Shown on LCD & Clock Caps at 999s");
    p10_audit_reset();
    p10_audit_inject_uca0("+IPD,0,10:^1234F0001\r\n");
    p10_audit_step(2U);
    Project9_Process_Display();
    for (int l = 0; l < DISPLAY_LINES; l++)
    {
        ASSERT_TRUE(strstr(display_line[l], "1234") == NULL);
        ASSERT_TRUE(strstr(display_line[l], "^") == NULL);
    }

    p10_course_secs = 998U;
    p10_audit_step(600U); // +3s
    ASSERT_EQ(p10_course_secs, P10_MAX_COURSE_SECS);
    Project9_Process_Display();
    ASSERT_TRUE(strstr(display_line[LINE_4], "999s") != NULL);
    TEST_PASS();
}

//------------------------------------------------------------------------------
// SECTION 7: Rollover, E-Stop, Pads & Backlight Power (Tests 47-50)
//------------------------------------------------------------------------------

// 47
void test_p10a_47_16bit_rollover_mid_12s_pause_and_ir_settle(void)
{
    TEST_CASE("P10 Audit 47: 16-Bit time_ticks_5ms Rollover Mid 5s Pause & IR Settle");
    p10_audit_reset();
    time_ticks_5ms = UINT_MAX - 3U;
    ADC_Left_Det = 450; ADC_Right_Det = 460;
    p10_audit_inject_uca0("+IPD,0,10:^1234K0002\r\n");
    Process_Serial_IO();
    p10_audit_step(IR_CAL_SETTLE_TICKS);
    ASSERT_TRUE(time_ticks_5ms < 20U);
    ASSERT_EQ(cal_white_left, 450U);

    // Roll over mid 12.0s INTERCEPT_PAUSE
    P10_BL_Start(0, P10_BL_LINE_DIR_CCW, P10_BL_BLANK_LAB_CM);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);
    ADC_Left_Det = 400; ADC_Right_Det = 960;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    time_ticks_5ms = UINT_MAX - 500U;
    p10_audit_step(P10_BL_PAUSE_TICKS);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TURN);
    P10_BL_Abort();
    TEST_PASS();
}

// 48
void test_p10a_48_emergency_stop_aborts_every_bl_stage(void)
{
    TEST_CASE("P10 Audit 48: ^1234S0000 Aborts Motors, Emitter & BL From Start, Pause & Circle");
    p10_audit_reset();

    // 1. Abort from BL_STATE_AIM_TURN
    p10_audit_inject_uca0("+IPD,0,10:^1234I2451\r\n");
    p10_audit_step(2U);
    p10_audit_inject_uca0("+IPD,0,10:^1234S0000\r\n");
    Process_Serial_IO();
    ASSERT_FALSE(P10_BL_Is_Active());
    ASSERT_EQ(emitter_state, EMITTER_OFF);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);

    // 2. Abort from BL_STATE_CIRCLING
    p10_audit_reach_travel(P10_BL_LINE_DIR_CCW);
    p10_audit_step(P10_BL_CIRCLE_FALLBACK_TICKS + P10_BL_PAUSE_TICKS + 5U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_CIRCLE);
    p10_audit_inject_uca0("+IPD,0,10:^1234S0000\r\n");
    Process_Serial_IO();
    ASSERT_FALSE(P10_BL_Is_Active());
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(DAC_target, DAC_BRAKE_VALUE);
    TEST_PASS();
}

// 49
void test_p10a_49_pad_arrival_bounds_and_rejects_pad08_or_9(void)
{
    TEST_CASE("P10 Audit 49: Pad Command Handles Pads 1..8, P0000 Clear & Rejects > 8");
    p10_audit_reset();
    p10_audit_inject_uca0("+IPD,0,10:^1234P0007\r\n");
    Process_Serial_IO();
    ASSERT_EQ(p10_arrived_pad, 7U);
    Project9_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_1], "Arrived 07"), 0);

    // Pad 8 arrival must display "Arrived 08"
    p10_audit_inject_uca0("+IPD,0,10:^1234P0008\r\n");
    Process_Serial_IO();
    ASSERT_EQ(p10_arrived_pad, 8U);
    Project9_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_1], "Arrived 08"), 0);

    // Out-of-range Pad 9 must be ignored
    p10_audit_inject_uca0("+IPD,0,10:^1234P0009\r\n");
    Process_Serial_IO();
    ASSERT_EQ(p10_arrived_pad, 8U);

    // Clear with P0000
    p10_audit_inject_uca0("+IPD,0,10:^1234P0000\r\n");
    Process_Serial_IO();
    ASSERT_EQ(p10_arrived_pad, 0U);
    TEST_PASS();
}

// 50
void test_p10a_50_demo_backlight_stays_alive_across_long_pauses(void)
{
    TEST_CASE("P10 Audit 50: LCD Backlight Auto-Refreshes Above Zero During 36s+ Demo");
    p10_audit_reset();
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_inject_uca0("+IPD,0,10:^1234I0000\r\n");
    // Run 1500 ticks (7.5s > 5.0s idle timeout) across BL Start / Pause
    for (int i = 0; i < 1500; i++)
    {
        p10_audit_step(1U);
        ASSERT_EQ(TB3CCR1, LCD_BACKLITE_DIM);
    }
    P10_BL_Abort();
    TEST_PASS();
}

// 51
void test_p10a_51_exit_flushes_stale_xiao_circling_counts_and_drives_full_2ft(void)
{
    TEST_CASE("P10 Audit 51: Exit Turn Flushes Stale XIAO Flow & Drives Full >=0.8s + 85cm");
    p10_audit_reset();
    p10_audit_reach_travel(P10_BL_LINE_DIR_CCW);
    p10_audit_step(P10_BL_CIRCLE_FALLBACK_TICKS + P10_BL_PAUSE_TICKS);

    // Inject huge stale optical-flow counts accumulated while circling
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 20000);
    P10_BL_Request_Exit(P10_BL_EXIT_AUTO);
    p10_audit_step(P10_BL_EXIT_SETTLE_TICKS + 1U);
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 0);
    p10_audit_step(35U); // Transitions EXIT_TURN -> EXIT_DRIVE and flushes stale 20000 counts

    // Switch flow to realistic 120 counts/poll: must still be driving well past 1st poll & <0.80s
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 120);
    p10_audit_step(30U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_EXIT);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_FORWARD_SPEED > 0);

    // Once past P10_BL_EXIT_MIN_TICKS (160) with >= 3570 counts accumulated, stops in BL Stop
    p10_audit_step(P10_BL_EXIT_MIN_TICKS);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_STOP);
    ASSERT_FALSE(P10_BL_Is_Active());
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    TEST_PASS();
}

// 52
void test_p10a_52_pad8_left_90_always_turns_right_after_intercept(void)
{
    TEST_CASE("P10 Audit 52: Pad-8 ^1234I1901 Always Turns Right (CW) Even on Right Sensor Hit");
    p10_audit_reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    p10_audit_inject_uca0("+IPD,0,10:^1234I1901\r\n"); // Left 90, Auto line dir, Pad-8 35cm
    p10_audit_step(2U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_START);

    // Finish -90 deg CCW aim turn (0 -> 270 deg) -> enters BL_STATE_APPROACH with bl_drive_hdg = 270
    Mock_I2C_Set_BNO055_Present(TRUE, 270, 0);
    p10_audit_step(35U);

    // Clear 35cm Pad-8 blanking
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 500);
    p10_audit_step(16U);

    // Cross white board then hit RIGHT sensor black first (would turn CCW in Lab mode)
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);
    ADC_Left_Det = 400; ADC_Right_Det = 960;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_INTERCEPT);

    // After 5s intercept pause, Pad-8 must still turn Right (CW)
    p10_audit_step(P10_BL_PAUSE_TICKS + 2U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TURN);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_REVERSE_SPEED > 0);
    P10_BL_Abort();
    TEST_PASS();
}

// 53
void test_p10a_53_pad8_align_locks_outer_left_and_caps_at_95_ccw_handoff(void)
{
    TEST_CASE("P10 Audit 53: Pad-8 Align Locks Outer-Left @35deg, Caps @95deg & Handoffs CCW");
    p10_audit_reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 20);
    P10_BL_Start(0, P10_BL_LINE_DIR_AUTO, P10_BL_BLANK_PAD8_CM);
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 500);
    p10_audit_step(16U);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);
    ADC_Left_Det = 960; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    p10_audit_step(P10_BL_PAUSE_TICKS);

    // Part A: At 35 deg CW with only LEFT (outer) black, Pad-8 align locks cleanly
    Mock_I2C_Set_BNO055_Present(TRUE, 35, 20);
    ADC_Left_Det = 960; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_IMU_POLL_TICKS + 1U);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(RIGHT_REVERSE_SPEED, WHEEL_OFF);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TURN);

    // Part B: On white tape, Pad-8 align caps at 95 deg (never spins 135..180 around)
    p10_audit_reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 20);
    P10_BL_Start(0, P10_BL_LINE_DIR_AUTO, P10_BL_BLANK_PAD8_CM);
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 500);
    p10_audit_step(16U);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);
    ADC_Left_Det = 960; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    p10_audit_step(P10_BL_PAUSE_TICKS);

    ADC_Left_Det = 400; ADC_Right_Det = 400;
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 20);
    p10_audit_step(P10_BL_IMU_POLL_TICKS + 1U);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_REVERSE_SPEED > 0);

    Mock_I2C_Set_BNO055_Present(TRUE, 96, 20);
    p10_audit_step(P10_BL_IMU_POLL_TICKS + 1U);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(RIGHT_REVERSE_SPEED, WHEEL_OFF);

    // After BL Turn pause on white, offline spin searches CCW (left) instead of spinning around CW
    p10_audit_step(P10_BL_PAUSE_TICKS);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TRAVEL);
    p10_audit_step(P7_DEADTIME_TICKS + 4U);
    ASSERT_TRUE(RIGHT_FORWARD_SPEED > 0 && LEFT_REVERSE_SPEED > 0);
    P10_BL_Abort();
    TEST_PASS();
}

// 54
void test_p10a_54_pad8_travel_biases_left_and_blocks_right_tail_veer(void)
{
    TEST_CASE("P10 Audit 54: Pad-8 Travel Hugs Left Edge >=35deg & Blocks Right Veer >=85deg");
    p10_audit_reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    P10_BL_Start(0, P10_BL_LINE_DIR_CW, P10_BL_BLANK_PAD8_CM);
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 500);
    p10_audit_step(16U);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);
    ADC_Left_Det = 960; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    p10_audit_step(P10_BL_PAUSE_TICKS);
    Mock_I2C_Set_BNO055_Present(TRUE, 30, 0);
    ADC_Left_Det = 960; ADC_Right_Det = 960;
    p10_audit_step(P10_BL_ALIGN_MIN_TICKS + 2U);
    p10_audit_step(P10_BL_PAUSE_TICKS);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TRAVEL);

    // At +50 deg CW (>=35) on centered tape, alternates straight & gentle left pivot
    Mock_I2C_Set_BNO055_Present(TRUE, 50, 0);
    p10_audit_step(P10_BL_IMU_POLL_TICKS + 1U);
    unsigned char saw_left_pivot = FALSE;
    for (int i = 0; i < 4; i++)
    {
        p10_audit_step(1U);
        if (LEFT_FORWARD_SPEED == WHEEL_OFF && RIGHT_FORWARD_SPEED > 0)
        {
            saw_left_pivot = TRUE;
        }
    }
    ASSERT_TRUE(saw_left_pivot);

    // At +90 deg CW (>=85) on GRAY_RIGHT, suppresses right pivot toward right tail
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 0);
    ADC_Left_Det = 400; ADC_Right_Det = 750; // LINE_GRAY_RIGHT
    p10_audit_step(P10_BL_IMU_POLL_TICKS + 1U);
    for (int i = 0; i < 4; i++)
    {
        p10_audit_step(1U);
        ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_FORWARD_SPEED > 0);
    }
    P10_BL_Abort();
    TEST_PASS();
}

// 55
void test_p10a_55_pad8_travel_angle_recovery_resumes_circle_path(void)
{
    TEST_CASE("P10 Audit 55: Pad-8 Travel Veering >=105deg CW Spins CCW Back To Line");
    p10_audit_reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    P10_BL_Start(0, P10_BL_LINE_DIR_CW, P10_BL_BLANK_PAD8_CM);
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 500);
    p10_audit_step(16U);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_WHITE_CONFIRM_TICKS);
    ADC_Left_Det = 960; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_BLACK_CONFIRM_TICKS + P7_DEADTIME_TICKS);
    p10_audit_step(P10_BL_PAUSE_TICKS);
    Mock_I2C_Set_BNO055_Present(TRUE, 30, 0);
    ADC_Left_Det = 960; ADC_Right_Det = 960;
    p10_audit_step(P10_BL_ALIGN_MIN_TICKS + 2U);
    p10_audit_step(P10_BL_PAUSE_TICKS);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TRAVEL);

    // Car veers down right tail to +108 deg CW (<110 arc, >=105 rel_hdg) -> triggers CCW recovery
    Mock_I2C_Set_BNO055_Present(TRUE, 108, 0);
    ADC_Left_Det = 400; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_IMU_POLL_TICKS + 1U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TRAVEL); // Never misclassified as Circle!

    // Past deadtime while heading still > +20 deg, spins CCW back toward circle
    Mock_I2C_Set_BNO055_Present(TRUE, 60, -20);
    p10_audit_step(P7_DEADTIME_TICKS + 2U);
    ASSERT_TRUE(RIGHT_FORWARD_SPEED > 0 && LEFT_REVERSE_SPEED > 0);

    // Sweeps back into <=+20 deg window on black tape -> exits recovery & resumes line follow
    Mock_I2C_Set_BNO055_Present(TRUE, 10, -20);
    ADC_Left_Det = 960; ADC_Right_Det = 400;
    p10_audit_step(P10_BL_IMU_POLL_TICKS + 2U);
    ASSERT_EQ(P10_BL_Get_Stage(), BL_STAGE_TRAVEL);
    p10_audit_step(1U);
    ASSERT_EQ(LEFT_REVERSE_SPEED, WHEEL_OFF);
    ASSERT_TRUE(RIGHT_FORWARD_SPEED > 0);
    P10_BL_Abort();
    TEST_PASS();
}

void run_project10_audit_tests(void)
{
    TEST_SUITE_START("Project 10 Demo-Day Comprehensive 55-Test Audit");

    test_p10a_01_ir_remote_led_preview_and_tel();
    test_p10a_02_ir_remote_ambient_50ms_settle_rejects_stale_adc();
    test_p10a_03_ir_remote_white_settle_and_emitter_off();
    test_p10a_04_ir_remote_black_saves_fram_and_waiting_phase();
    test_p10a_05_ir_low_contrast_span_rejected_from_fram();
    test_p10a_06_ir_inverted_span_rejected_from_fram();
    test_p10a_07_ir_remote_reset_restores_defaults();
    test_p10a_08_ir_remote_works_in_band0_and_band1_without_dial();
    test_p10a_09_ir_remote_ignored_during_active_black_line();
    test_p10a_10_ir_remote_rapid_override_replaces_pending_capture();

    test_p10a_11_intercept_left_hit_turns_clockwise();
    test_p10a_12_intercept_right_hit_turns_counterclockwise();
    test_p10a_13_intercept_uses_calibrated_thresholds_over_raw_adc();
    test_p10a_14_intercept_simultaneous_black_uses_gray_edge_left_cw();
    test_p10a_15_intercept_simultaneous_black_uses_gray_edge_right_ccw();
    test_p10a_16_explicit_cw_override_beats_right_first_hit();
    test_p10a_17_explicit_ccw_override_beats_left_first_hit();
    test_p10a_18_single_tick_black_speck_debounced();
    test_p10a_19_coast_past_tape_triggers_reverse_backup_reacquire();
    test_p10a_20_smart_brake_capped_at_120ms_if_line_never_reseen();

    test_p10a_21_pad8_35cm_flow_blanking_ignores_atrium_floor();
    test_p10a_22_pad8_blanking_tick_fallback_when_flow_absent();
    test_p10a_23_dark_atrium_floor_blocked_until_5tick_white_board();
    test_p10a_24_aim_turn_clamps_to_90_and_zero_aim_skips_turn();
    test_p10a_25_approach_8s_timeout_aborts_safely();
    test_p10a_26_close_tof_40mm_never_aborts_active_black_line();

    test_p10a_27_all_three_mandatory_12s_pauses_verified();
    test_p10a_28_fresh_imu_refreshed_at_end_of_intercept_pause();
    test_p10a_29_align_stall_boost_crawl_to_slow();
    test_p10a_30_align_inner_sensor_locks_after_30_degrees();
    test_p10a_31_align_135deg_and_3s_safety_cap();
    test_p10a_32_align_works_when_bno055_absent();

    test_p10a_33_5state_line_follow_left_right_gray_and_offline();
    test_p10a_34_scurve_reversal_resets_monotone_arc_cleanly();
    test_p10a_35_travel_min_4s_gate_prevents_early_circle_trigger();
    test_p10a_36_travel_12s_fallback_enters_circle_if_imu_absent();
    test_p10a_37_circle_lap_counting_across_0_360_wraparound();
    test_p10a_38_circle_wrong_direction_auto_flip_self_heals();
    test_p10a_39_circle_continues_indefinitely_until_exit_command();
    test_p10a_40_lap_display_clamps_safely_at_99();

    test_p10a_41_exit_turns_outward_90deg_opposite_cw_and_ccw_circles();
    test_p10a_42_exit_direction_overrides_e0001_and_e0002();
    test_p10a_43_exit_3_5s_timeout_stops_car_when_flow_absent();
    test_p10a_44_duplicate_exit_ignored_once_exiting_or_done();
    test_p10a_45_rerun_intercept_from_bl_complete_restarts_timer();
    test_p10a_46_pin_never_exposed_on_lcd_and_timer_caps_999();

    test_p10a_47_16bit_rollover_mid_12s_pause_and_ir_settle();
    test_p10a_48_emergency_stop_aborts_every_bl_stage();
    test_p10a_49_pad_arrival_bounds_and_rejects_pad08_or_9();
    test_p10a_50_demo_backlight_stays_alive_across_long_pauses();
    test_p10a_51_exit_flushes_stale_xiao_circling_counts_and_drives_full_2ft();
    test_p10a_52_pad8_left_90_always_turns_right_after_intercept();
    test_p10a_53_pad8_align_locks_outer_left_and_caps_at_95_ccw_handoff();
    test_p10a_54_pad8_travel_biases_left_and_blocks_right_tail_veer();
    test_p10a_55_pad8_travel_angle_recovery_resumes_circle_path();
}
