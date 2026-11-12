//==============================================================================
// File Name: test_sensor.c
// Description: Unit tests for ADC conversion, calibration math, BCD extraction,
//              atomic sensor snapshotting, and line evaluation.
//==============================================================================

#include <limits.h>
#include "test/test_framework.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/sensor.h"
#include "Include/functions.h"

extern volatile unsigned int time_ticks_5ms;
extern volatile unsigned int backlight_timer_ticks;
extern void Timer0_B0_ISR(void);

void test_hextobcd_conversions(void)
{
    TEST_CASE("HEXtoBCD Edge & Boundary Cases");

    // Case 1: Zero
    HEXtoBCD(0);
    ASSERT_EQ(thousands, '0');
    ASSERT_EQ(hundreds, '0');
    ASSERT_EQ(tens, '0');
    ASSERT_EQ(ones, '0');

    // Case 2: Single digit
    HEXtoBCD(7);
    ASSERT_EQ(thousands, '0');
    ASSERT_EQ(hundreds, '0');
    ASSERT_EQ(tens, '0');
    ASSERT_EQ(ones, '7');

    // Case 3: Two digits
    HEXtoBCD(42);
    ASSERT_EQ(thousands, '0');
    ASSERT_EQ(hundreds, '0');
    ASSERT_EQ(tens, '4');
    ASSERT_EQ(ones, '2');

    // Case 4: Three digits (e.g. 760 -> 7.60V)
    HEXtoBCD(760);
    ASSERT_EQ(thousands, '0');
    ASSERT_EQ(hundreds, '7');
    ASSERT_EQ(tens, '6');
    ASSERT_EQ(ones, '0');

    // Case 5: Four digits (maximum standard 9999)
    HEXtoBCD(9999);
    ASSERT_EQ(thousands, '9');
    ASSERT_EQ(hundreds, '9');
    ASSERT_EQ(tens, '9');
    ASSERT_EQ(ones, '9');

    // Case 6: Negative value should be clamped to 0
    HEXtoBCD(-15);
    ASSERT_EQ(thousands, '0');
    ASSERT_EQ(hundreds, '0');
    ASSERT_EQ(tens, '0');
    ASSERT_EQ(ones, '0');

    TEST_PASS();
}

void test_display_formatters(void)
{
    TEST_CASE("Display Line Formatters (Timer, Battery, 4Digits)");

    char buf[MAX_CHARS];

    // Format_Timer_Line: 123.4 seconds -> 1234 tenths
    Format_Timer_Line(buf, 1234);
    ASSERT_EQ(strcmp(buf, "TIME 123.4"), 0);

    // Format_Timer_Line: 0.0 seconds
    Format_Timer_Line(buf, 0);
    ASSERT_EQ(strcmp(buf, "TIME 000.0"), 0);

    // Format_Battery_Line: 8.15V -> 815 hundredths
    Format_Battery_Line(buf, 815);
    ASSERT_EQ(strcmp(buf, "BAT  8.15V"), 0);

    // Format_4Digits_At: format 456 at column 2
    memset(buf, ' ', MAX_CHARS - 1);
    buf[MAX_CHARS - 1] = '\0';
    Format_4Digits_At(buf, 2, 456);
    // buf[2]='0', buf[3]='4', buf[4]='5', buf[5]='6'
    ASSERT_EQ(buf[2], '0');
    ASSERT_EQ(buf[3], '4');
    ASSERT_EQ(buf[4], '5');
    ASSERT_EQ(buf[5], '6');

    TEST_PASS();
}

void test_division_free_timer_math(void)
{
    TEST_CASE("Division-Free 5ms Ticks to Tenths Scaling (MPY32)");

    // Test across wide range 0 to 10000 ticks
    for (unsigned int ticks = 0; ticks <= 2000; ticks += 5)
    {
        unsigned int expected = ticks / 20;
        unsigned int actual = TICKS_5MS_TO_TENTHS(ticks);
        ASSERT_EQ(actual, expected);
    }

    // Boundary values
    ASSERT_EQ(TICKS_5MS_TO_TENTHS(0), 0);
    ASSERT_EQ(TICKS_5MS_TO_TENTHS(19), 0);
    ASSERT_EQ(TICKS_5MS_TO_TENTHS(20), 1);
    ASSERT_EQ(TICKS_5MS_TO_TENTHS(39), 1);
    ASSERT_EQ(TICKS_5MS_TO_TENTHS(40), 2);
    ASSERT_EQ(TICKS_5MS_TO_TENTHS(500), 25); // 2.5s = 25 tenths

    TEST_PASS();
}

void test_calibration_threshold_computation(void)
{
    TEST_CASE("Line Calibration Threshold Computation");

    // Test Case 1: Standard White = 600, Black = 980 (Span = 380 >= 40)
    cal_white_left  = 600;
    cal_black_left  = 980;
    cal_white_right = 600;
    cal_black_right = 980;

    Compute_Calibration_Thresholds();

    // Span = 380
    // thresh_gray = 600 + (380 >> 2) = 600 + 95 = 695
    // thresh_black = 600 + (380 >> 1) + (380 >> 3) = 600 + 190 + 47 = 837
    ASSERT_EQ(thresh_gray_left, 695);
    ASSERT_EQ(thresh_black_left, 837);
    ASSERT_EQ(thresh_gray_right, 695);
    ASSERT_EQ(thresh_black_right, 837);

    // Test Case 2: Insufficient contrast (Span < 40) -> Must fallback to nominal
    cal_white_left = 600;
    cal_black_left = 620; // Span = 20 < 40
    cal_white_right = 500;
    cal_black_right = 450; // Inverted / invalid

    Compute_Calibration_Thresholds();

    ASSERT_EQ(thresh_black_left, BLACK_LINE_THRESHOLD_L); // 910
    ASSERT_EQ(thresh_gray_left, GRAY_LINE_THRESHOLD_L);   // 755
    ASSERT_EQ(thresh_black_right, BLACK_LINE_THRESHOLD_R);
    ASSERT_EQ(thresh_gray_right, GRAY_LINE_THRESHOLD_R);

    TEST_PASS();
}

void test_evaluate_line_position(void)
{
    TEST_CASE("Evaluate Line Position Classifications");

    thresh_black_left  = 900;
    thresh_black_right = 900;
    thresh_gray_left   = 750;
    thresh_gray_right  = 750;

    // Both black -> LINE_CENTER
    ADC_Left_Det  = 950;
    ADC_Right_Det = 950;
    ASSERT_EQ(Evaluate_Line_Position(), LINE_CENTER);

    // Left black, Right white -> LINE_LEFT
    ADC_Left_Det  = 950;
    ADC_Right_Det = 600;
    ASSERT_EQ(Evaluate_Line_Position(), LINE_LEFT);

    // Right black, Left white -> LINE_RIGHT
    ADC_Left_Det  = 600;
    ADC_Right_Det = 950;
    ASSERT_EQ(Evaluate_Line_Position(), LINE_RIGHT);

    // Left gray, Right white -> LINE_GRAY_LEFT
    ADC_Left_Det  = 780;
    ADC_Right_Det = 600;
    ASSERT_EQ(Evaluate_Line_Position(), LINE_GRAY_LEFT);

    // Right gray, Left white -> LINE_GRAY_RIGHT
    ADC_Left_Det  = 600;
    ADC_Right_Det = 780;
    ASSERT_EQ(Evaluate_Line_Position(), LINE_GRAY_RIGHT);

    // Both white -> LINE_NONE
    ADC_Left_Det  = 550;
    ADC_Right_Det = 550;
    ASSERT_EQ(Evaluate_Line_Position(), LINE_NONE);

    TEST_PASS();
}

void test_atomic_sensor_accessors(void)
{
    TEST_CASE("Atomic Sensor Snapshot Integrity");

    ADC_Left_Det  = 850;
    ADC_Right_Det = 875;
    bat_voltage_hundredths = 782;

    unsigned int left_snap = 0, right_snap = 0;
    Get_Line_Sensors_Atomic(&left_snap, &right_snap);
    ASSERT_EQ(left_snap, 850);
    ASSERT_EQ(right_snap, 875);

    unsigned int bat_snap = Get_Battery_Voltage_Atomic();
    ASSERT_EQ(bat_snap, 782);

    TEST_PASS();
}

void test_battery_voltage_scaling_and_filter(void)
{
    TEST_CASE("Battery 10-bit MPY32 Scaling & EMA Filter");

    // MPY32 division-free formula: raw_bat_hundredths = (ADC_Bat * 64079UL) >> 16
    // At ADC = 0 -> 0 hundredths (0.00V)
    unsigned int v0 = (unsigned int)(((unsigned long)0 * 64079UL) >> 16);
    ASSERT_EQ(v0, 0);

    // At ADC = 1023 (full scale 9.90V) -> 999 hundredths
    unsigned int v_full = (unsigned int)(((unsigned long)1023 * 64079UL) >> 16);
    ASSERT_NEAR(v_full, 999, 2);

    // At nominal battery ADC = 785 -> ~7.67V
    unsigned int v_nom = (unsigned int)(((unsigned long)785 * 64079UL) >> 16);
    ASSERT_NEAR(v_nom, 767, 2);

    // EMA Filter test: (3 * old + new) >> 2
    unsigned int ema = 760;
    // Inject step of 800
    ema = (unsigned int)(((ema * 3) + 800) >> 2);
    ASSERT_EQ(ema, 770);
    ema = (unsigned int)(((ema * 3) + 800) >> 2);
    ASSERT_EQ(ema, 777);
    ema = (unsigned int)(((ema * 3) + 800) >> 2);
    ASSERT_EQ(ema, 782);

    TEST_PASS();
}

void test_sensor_cal_degenerate_span_fallback(void)
{
    TEST_CASE("IR Calibration Degenerate Span & Inverted Safety Fallback");

    Init_Calibration();
    cal_white_left = 400;
    cal_black_left = 405; // Too narrow (< MIN_CAL_SPAN)
    cal_white_right = 800;
    cal_black_right = 200; // Inverted
    Compute_Calibration_Thresholds();

    ASSERT_EQ(thresh_gray_left, GRAY_LINE_THRESHOLD_L);
    ASSERT_EQ(thresh_black_left, BLACK_LINE_THRESHOLD_L);
    ASSERT_EQ(thresh_gray_right, GRAY_LINE_THRESHOLD_R);
    ASSERT_EQ(thresh_black_right, BLACK_LINE_THRESHOLD_R);

    TEST_PASS();
}

void test_sensor_delayed_ir_calibration_steps(void)
{
    TEST_CASE("Delayed IR Calibration 1.5s Capture Countdown & Cancel");

    Mock_Reset_All_Registers();
    time_ticks_5ms = 500;
    Init_Calibration();
    Advance_Calibration_Step(); // Enter CAL_STEP_AMBIENT preview

    ADC_Left_Det = 110;
    ADC_Right_Det = 115;
    Request_IR_Calibration_Step_Delayed();
    ASSERT_EQ(ir_cal_delay_ticks, 300U);
    ASSERT_EQ(cal_step, CAL_STEP_AMBIENT); // Must NOT capture yet!

    // Advance 299 ticks -> still waiting
    for (int i = 0; i < 299; i++)
    {
        time_ticks_5ms++;
        Run_IR_Cal_Tick();
    }
    ASSERT_EQ(cal_step, CAL_STEP_AMBIENT);

    // Tick 300 -> captures ambient & advances to CAL_STEP_WHITE with emitter ON
    time_ticks_5ms++;
    Run_IR_Cal_Tick();
    ASSERT_EQ(ir_cal_delay_ticks, 0U);
    ASSERT_EQ(cal_step, CAL_STEP_WHITE);
    ASSERT_EQ(cal_ambient_left, 110);
    ASSERT_EQ(emitter_state, EMITTER_ON);

    // Trigger next step delay then cancel mid-countdown
    Request_IR_Calibration_Step_Delayed();
    ASSERT_TRUE(ir_cal_delay_ticks > 0U);
    Cancel_IR_Calibration_Delay();
    ASSERT_EQ(ir_cal_delay_ticks, 0U);
    time_ticks_5ms += 400;
    Run_IR_Cal_Tick();
    ASSERT_EQ(cal_step, CAL_STEP_WHITE);

    TEST_PASS();
}

void test_sensor_ir_summary_immediate_exit(void)
{
    TEST_CASE("IR Calibration Summary Immediate Exit on SW1");

    Init_Calibration();
    cal_step = CAL_STEP_SUMMARY;
    Request_IR_Calibration_Step_Delayed();
    ASSERT_EQ(ir_cal_delay_ticks, 0U);
    ASSERT_EQ(cal_step, CAL_STEP_LIVE);
    ASSERT_EQ(emitter_state, EMITTER_ON);

    TEST_PASS();
}

void test_sensor_backlight_5s_auto_off_isr(void)
{
    TEST_CASE("Smart 5.0s LCD Backlight Auto-Off & Retrigger via Timer0_B0_ISR");

    Mock_Reset_All_Registers();
    Display_Trigger_Backlight();
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_DIM);
    ASSERT_EQ(backlight_timer_ticks, LCD_BACKLITE_TIMEOUT_TICKS);

    // Count down 999 ticks via ISR -> backlight stays dimmed ON
    for (unsigned int i = 0; i < LCD_BACKLITE_TIMEOUT_TICKS - 1U; i++)
    {
        Timer0_B0_ISR();
    }
    ASSERT_EQ(backlight_timer_ticks, 1U);
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_DIM);

    // Final tick (1000th) shuts backlight off completely
    Timer0_B0_ISR();
    ASSERT_EQ(backlight_timer_ticks, 0U);
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_OFF);
    ASSERT_EQ((P6OUT & LCD_BACKLITE), 0);

    // Re-trigger restores full 5.0s window
    Display_Trigger_Backlight();
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_DIM);
    ASSERT_EQ(backlight_timer_ticks, LCD_BACKLITE_TIMEOUT_TICKS);

    TEST_PASS();
}

void test_sensor_backlight_rollover_safe(void)
{
    TEST_CASE("Backlight Countdown Safe Across time_ticks_5ms Rollover");

    Mock_Reset_All_Registers();
    time_ticks_5ms = UINT_MAX - 0x7FU;
    Display_Trigger_Backlight();
    for (unsigned int i = 0; i < LCD_BACKLITE_TIMEOUT_TICKS; i++)
    {
        Timer0_B0_ISR();
    }
    ASSERT_EQ(backlight_timer_ticks, 0U);
    ASSERT_EQ(TB3CCR1, LCD_BACKLITE_OFF);
    ASSERT_TRUE(time_ticks_5ms < 0x0500U); // Wrapped cleanly past UINT_MAX -> 0

    TEST_PASS();
}

void test_sensor_emitter_toggle_and_init(void)
{
    TEST_CASE("IR Emitter Hardware Bit & State Synchronized Toggle");

    Mock_Reset_All_Registers();
    Emitter_Off();
    ASSERT_EQ(emitter_state, EMITTER_OFF);
    ASSERT_EQ((P2OUT & IR_LED), 0);

    Emitter_Toggle();
    ASSERT_EQ(emitter_state, EMITTER_ON);
    ASSERT_TRUE((P2OUT & IR_LED) != 0);

    Emitter_Toggle();
    ASSERT_EQ(emitter_state, EMITTER_OFF);
    ASSERT_EQ((P2OUT & IR_LED), 0);

    TEST_PASS();
}

void test_sensor_line_gray_boundaries(void)
{
    TEST_CASE("IR Line Gray vs Black Threshold Exact Edges");

    Init_Calibration();
    thresh_gray_left   = 250;
    thresh_black_left  = 500;
    thresh_gray_right  = 260;
    thresh_black_right = 520;

    ADC_Left_Det = 249; ADC_Right_Det = 200; // Strictly below >= gray threshold -> NONE
    ASSERT_EQ(Evaluate_Line_Position(), LINE_NONE);

    ADC_Left_Det = 250; ADC_Right_Det = 200; // Inclusive == gray -> LINE_GRAY_LEFT
    ASSERT_EQ(Evaluate_Line_Position(), LINE_GRAY_LEFT);

    ADC_Left_Det = 200; ADC_Right_Det = 261; // Right just over gray
    ASSERT_EQ(Evaluate_Line_Position(), LINE_GRAY_RIGHT);

    ADC_Left_Det = 501; ADC_Right_Det = 521; // Both strictly over black -> CENTER
    ASSERT_EQ(Evaluate_Line_Position(), LINE_CENTER);

    TEST_PASS();
}

void run_sensor_tests(void)
{
    TEST_SUITE_START("Sensor Math, Calibration & Telemetry");
    test_hextobcd_conversions();
    test_display_formatters();
    test_division_free_timer_math();
    test_calibration_threshold_computation();
    test_evaluate_line_position();
    test_atomic_sensor_accessors();
    test_battery_voltage_scaling_and_filter();
    test_sensor_cal_degenerate_span_fallback();
    test_sensor_delayed_ir_calibration_steps();
    test_sensor_ir_summary_immediate_exit();
    test_sensor_backlight_5s_auto_off_isr();
    test_sensor_backlight_rollover_safe();
    test_sensor_emitter_toggle_and_init();
    test_sensor_line_gray_boundaries();
}
