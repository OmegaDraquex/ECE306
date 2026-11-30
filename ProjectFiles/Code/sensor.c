//==============================================================================
// File Name: sensor.c
// Description: Analog-to-Digital Converter (ADC) configuration, 4-channel
//              interrupt sequencer (Thumbwheel A5, Left Detector A2, Right
//              Detector A3, Battery Monitor A8), EMA-filtered 2x 18650 battery
//              voltage tracking, IR emitter control, division-free BCD
//              conversion, and Project 7 calibration engine.
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/sensor.h"
#include "Include/serial.h"
#include "Include/project10.h"

char thousands = '0';
char hundreds  = '0';
char tens      = '0';
char ones      = '0';

volatile unsigned int ADC_Thumb     = RESET_STATE; // Channel A5 (P1.5)
volatile unsigned int ADC_Left_Det  = RESET_STATE; // Channel A2 (P1.2)
volatile unsigned int ADC_Right_Det = RESET_STATE; // Channel A3 (P1.3)
volatile unsigned int ADC_Bat       = RESET_STATE; // Channel A8 (P5.0)
volatile unsigned int bat_voltage_hundredths = RESET_STATE; // e.g. 815 = 8.15V

volatile unsigned char adc_char       = ADC_CHANNEL_THUMB;
volatile unsigned char adc_data_ready = FALSE;

unsigned char emitter_state = EMITTER_OFF;

unsigned char cal_step         = CAL_STEP_LIVE;
unsigned int cal_ambient_left  = DEFAULT_AMBIENT_L;
unsigned int cal_ambient_right = DEFAULT_AMBIENT_R;
unsigned int cal_white_left    = DEFAULT_WHITE_L;
unsigned int cal_white_right   = DEFAULT_WHITE_R;
unsigned int cal_black_left    = DEFAULT_BLACK_L;
unsigned int cal_black_right   = DEFAULT_BLACK_R;

unsigned int thresh_black_left  = BLACK_LINE_THRESHOLD_L;
unsigned int thresh_black_right = BLACK_LINE_THRESHOLD_R;
unsigned int thresh_gray_left   = GRAY_LINE_THRESHOLD_L;
unsigned int thresh_gray_right  = GRAY_LINE_THRESHOLD_R;

volatile unsigned int ir_cal_delay_ticks = 0;
static unsigned int ir_cal_last_tick     = 0;
static unsigned char ir_remote_cmd       = IR_REMOTE_CMD_NONE;
unsigned char ir_calibrated_flag         = FALSE;

#pragma PERSISTENT(fram_ir_cal)
IR_Calibration_FRAM_t fram_ir_cal = {
    DEFAULT_AMBIENT_L,
    DEFAULT_AMBIENT_R,
    DEFAULT_WHITE_L,
    DEFAULT_WHITE_R,
    DEFAULT_BLACK_L,
    DEFAULT_BLACK_R
};

#pragma PERSISTENT(fram_ir_magic)
unsigned int fram_ir_magic = 0x0000U;

extern volatile unsigned int time_ticks_5ms;
extern volatile unsigned char display_changed;

void Init_ADC(void)
{
    ADCCTL0 &= ~ADCENC;

    ADCCTL0 = CLEAR_REGISTER;
    ADCCTL0 |= ADCSHT_2;
    ADCCTL0 |= ADCMSC;
    ADCCTL0 |= ADCON;

    ADCCTL1 = CLEAR_REGISTER;
    ADCCTL1 |= ADCSHS_0;
    ADCCTL1 |= ADCSHP;
    ADCCTL1 &= ~ADCISSH;
    ADCCTL1 |= ADCDIV_0;
    ADCCTL1 |= ADCSSEL_0;
    ADCCTL1 |= ADCCONSEQ_0;

    ADCCTL2 = CLEAR_REGISTER;
    ADCCTL2 |= ADCPDIV0;
    ADCCTL2 |= ADCRES_2;
    ADCCTL2 &= ~ADCDF;
    ADCCTL2 &= ~ADCSR;

    ADCMCTL0 = CLEAR_REGISTER;
    ADCMCTL0 |= ADCSREF_0;
    ADCMCTL0 |= ADCINCH_5;

    ADCIFG = CLEAR_REGISTER;
    ADCIE |= ADCIE0;
    ADCCTL0 |= ADCENC;
    ADCCTL0 |= ADCSC;
}

void Start_ADC_Sequence(void)
{
    if (!(ADCCTL1 & ADCBUSY))
    {
        adc_char = ADC_CHANNEL_THUMB;
        ADCCTL0 &= ~ADCENC;
        ADCMCTL0 = (ADCMCTL0 & ~ADCINCH_15) | ADCINCH_5;
        ADCCTL0 |= ADCENC | ADCSC;
    }
}

#pragma vector = ADC_VECTOR
__interrupt void ADC_ISR(void)
{
    unsigned int raw_bat_hundredths;

    switch (__even_in_range(ADCIV, ADCIV_ADCIFG))
    {
        case ADCIV_NONE:
        case ADCIV_ADCOVIFG:
        case ADCIV_ADCTOVIFG:
        case ADCIV_ADCHIIFG:
        case ADCIV_ADCLOIFG:
        case ADCIV_ADCINIFG:
            break;

        case ADCIV_ADCIFG:
            ADCCTL0 &= ~ADCENC;
            switch (adc_char)
            {
                case ADC_CHANNEL_THUMB:
                    ADC_Thumb = ADCMEM0 >> ADC_SHIFT_12_TO_10;
                    ADCMCTL0 = (ADCMCTL0 & ~ADCINCH_15) | ADCINCH_2;
                    adc_char = ADC_CHANNEL_LEFT;
                    ADCCTL0 |= ADCENC | ADCSC;
                    break;

                case ADC_CHANNEL_LEFT:
                    ADC_Left_Det = ADCMEM0 >> ADC_SHIFT_12_TO_10;
                    ADCMCTL0 = (ADCMCTL0 & ~ADCINCH_15) | ADCINCH_3;
                    adc_char = ADC_CHANNEL_RIGHT;
                    ADCCTL0 |= ADCENC | ADCSC;
                    break;

                case ADC_CHANNEL_RIGHT:
                    ADC_Right_Det = ADCMEM0 >> ADC_SHIFT_12_TO_10;
                    ADCMCTL0 = (ADCMCTL0 & ~ADCINCH_15) | ADCINCH_8;
                    adc_char = ADC_CHANNEL_BAT;
                    ADCCTL0 |= ADCENC | ADCSC;
                    break;

                case ADC_CHANNEL_BAT:
                    ADC_Bat = ADCMEM0 >> ADC_SHIFT_12_TO_10;
                    // Division-free exact 10-bit scaling via MPY32: (ADC_Bat * 1000) / 1023 ~= (ADC_Bat * 64079UL) >> 16
                    raw_bat_hundredths = (unsigned int)(((unsigned long)ADC_Bat * 64079UL) >> 16);
                    if (bat_voltage_hundredths == RESET_STATE)
                    {
                        bat_voltage_hundredths = raw_bat_hundredths;
                    }
                    else
                    {
                        // Division-free 4-sample EMA filter: (3 * old + new) >> 2
                        bat_voltage_hundredths = (unsigned int)(((bat_voltage_hundredths * BAT_EMA_WEIGHT_OLD) + raw_bat_hundredths) >> BAT_EMA_SHIFT);
                    }
                    ADCMCTL0 = (ADCMCTL0 & ~ADCINCH_15) | ADCINCH_5;
                    adc_char = ADC_CHANNEL_THUMB;
                    adc_data_ready = TRUE;
                    ADCCTL0 |= ADCENC;
                    break;

                default:
                    adc_char = ADC_CHANNEL_THUMB;
                    ADCMCTL0 = (ADCMCTL0 & ~ADCINCH_15) | ADCINCH_5;
                    ADCCTL0 |= ADCENC;
                    break;
            }
            break;

        default:
            break;
    }
}

void HEXtoBCD(int hex_value)
{
    if (hex_value < RESET_STATE)
    {
        hex_value = RESET_STATE;
    }

    thousands = RESET_STATE;
    while (hex_value >= BCD_THOUSANDS_WEIGHT)
    {
        hex_value -= BCD_THOUSANDS_WEIGHT;
        thousands++;
    }

    hundreds = RESET_STATE;
    while (hex_value >= BCD_HUNDREDS_WEIGHT)
    {
        hex_value -= BCD_HUNDREDS_WEIGHT;
        hundreds++;
    }

    tens = RESET_STATE;
    while (hex_value >= BCD_TENS_WEIGHT)
    {
        hex_value -= BCD_TENS_WEIGHT;
        tens++;
    }

    ones = RESET_STATE;
    while (hex_value >= BCD_ONES_WEIGHT)
    {
        hex_value -= BCD_ONES_WEIGHT;
        ones++;
    }

    thousands |= ASCII_CHAR_OFFSET;
    hundreds  |= ASCII_CHAR_OFFSET;
    tens      |= ASCII_CHAR_OFFSET;
    ones      |= ASCII_CHAR_OFFSET;
}

void Emitter_On(void)
{
    P2OUT |= IR_LED;
    emitter_state = EMITTER_ON;
}

void Emitter_Off(void)
{
    P2OUT &= ~IR_LED;
    emitter_state = EMITTER_OFF;
}

void Emitter_Toggle(void)
{
    if (emitter_state == EMITTER_ON)
    {
        Emitter_Off();
    }
    else
    {
        Emitter_On();
    }
}

void Init_Calibration(void)
{
    ir_cal_delay_ticks = RESET_STATE;
    ir_remote_cmd      = IR_REMOTE_CMD_NONE;
    cal_step           = CAL_STEP_LIVE;
    cal_ambient_left  = DEFAULT_AMBIENT_L;
    cal_ambient_right = DEFAULT_AMBIENT_R;
    cal_white_left    = DEFAULT_WHITE_L;
    cal_white_right   = DEFAULT_WHITE_R;
    cal_black_left    = DEFAULT_BLACK_L;
    cal_black_right   = DEFAULT_BLACK_R;

    thresh_black_left  = BLACK_LINE_THRESHOLD_L;
    thresh_black_right = BLACK_LINE_THRESHOLD_R;
    thresh_gray_left   = GRAY_LINE_THRESHOLD_L;
    thresh_gray_right  = GRAY_LINE_THRESHOLD_R;
    ir_calibrated_flag = FALSE;
}

//------------------------------------------------------------------------------
// Function: IR_Span_Is_Valid
// Description: Verifies non-inverted contrast >= MIN_CAL_SPAN on both detectors.
// Inputs: w_l, b_l, w_r, b_r - White and Black 10-bit ADC thresholds
// Outputs: TRUE when both channels are valid, FALSE otherwise
//------------------------------------------------------------------------------
static unsigned char IR_Span_Is_Valid(unsigned int w_l, unsigned int b_l,
                                      unsigned int w_r, unsigned int b_r)
{
    unsigned char l_ok = (b_l <= ADC_MAX_10BIT) && (b_l > w_l) && ((b_l - w_l) >= MIN_CAL_SPAN);
    unsigned char r_ok = (b_r <= ADC_MAX_10BIT) && (b_r > w_r) && ((b_r - w_r) >= MIN_CAL_SPAN);
    return (l_ok && r_ok) ? TRUE : FALSE;
}

//------------------------------------------------------------------------------
// Function: Save_IR_Calibration_To_FRAM
// Description: Persists measured Ambient/White/Black IR thresholds into FRAM.
// Inputs: None (reads cal_ambient_*, cal_white_*, cal_black_*)
// Outputs: None (sets fram_ir_cal, fram_ir_magic, ir_calibrated_flag)
//------------------------------------------------------------------------------
void Save_IR_Calibration_To_FRAM(void)
{
    if (!IR_Span_Is_Valid(cal_white_left, cal_black_left, cal_white_right, cal_black_right))
    {
        ir_calibrated_flag = FALSE;
        return;
    }

#ifdef __MSP430FR2355__
    unsigned int prev_frwp = SYSCFG0 & (PFWP | DFWP);
    SYSCFG0 = FRWPPW;
#endif
    fram_ir_cal.ambient_left  = cal_ambient_left;
    fram_ir_cal.ambient_right = cal_ambient_right;
    fram_ir_cal.white_left    = cal_white_left;
    fram_ir_cal.white_right   = cal_white_right;
    fram_ir_cal.black_left    = cal_black_left;
    fram_ir_cal.black_right   = cal_black_right;
    fram_ir_magic             = IR_CAL_MAGIC_VALID;
#ifdef __MSP430FR2355__
    SYSCFG0 = FRWPPW | prev_frwp;
#endif
    ir_calibrated_flag = TRUE;
}

//------------------------------------------------------------------------------
// Function: Load_IR_Calibration_From_FRAM
// Description: Restores FRAM-persisted IR calibration at boot if valid spans
//              exist; otherwise retains safe compiled defaults.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
void Load_IR_Calibration_From_FRAM(void)
{
    if (fram_ir_magic == IR_CAL_MAGIC_VALID &&
        IR_Span_Is_Valid(fram_ir_cal.white_left, fram_ir_cal.black_left,
                         fram_ir_cal.white_right, fram_ir_cal.black_right))
    {
        cal_ambient_left  = fram_ir_cal.ambient_left;
        cal_ambient_right = fram_ir_cal.ambient_right;
        cal_white_left    = fram_ir_cal.white_left;
        cal_white_right   = fram_ir_cal.white_right;
        cal_black_left    = fram_ir_cal.black_left;
        cal_black_right   = fram_ir_cal.black_right;
        Compute_Calibration_Thresholds();
        ir_calibrated_flag = TRUE;
        return;
    }
    Init_Calibration();
}

void Compute_Calibration_Thresholds(void)
{
    unsigned int span_left;
    unsigned int span_right;

    if ((cal_black_left > cal_white_left) &&
        ((cal_black_left - cal_white_left) >= MIN_CAL_SPAN))
    {
        span_left = cal_black_left - cal_white_left;
        thresh_gray_left  = cal_white_left + (span_left >> SHIFT_DIV_4);
        thresh_black_left = cal_white_left + (span_left >> SHIFT_DIV_2) + (span_left >> SHIFT_DIV_8);
    }
    else
    {
        thresh_gray_left  = GRAY_LINE_THRESHOLD_L;
        thresh_black_left = BLACK_LINE_THRESHOLD_L;
    }

    if ((cal_black_right > cal_white_right) &&
        ((cal_black_right - cal_white_right) >= MIN_CAL_SPAN))
    {
        span_right = cal_black_right - cal_white_right;
        thresh_gray_right  = cal_white_right + (span_right >> SHIFT_DIV_4);
        thresh_black_right = cal_white_right + (span_right >> SHIFT_DIV_2) + (span_right >> SHIFT_DIV_8);
    }
    else
    {
        thresh_gray_right  = GRAY_LINE_THRESHOLD_R;
        thresh_black_right = BLACK_LINE_THRESHOLD_R;
    }
}

void Advance_Calibration_Step(void)
{
    switch (cal_step)
    {
        case CAL_STEP_LIVE:
            Emitter_Off();
            cal_step = CAL_STEP_AMBIENT;
            break;

        case CAL_STEP_AMBIENT:
            cal_ambient_left  = ADC_Left_Det;
            cal_ambient_right = ADC_Right_Det;
            Emitter_On();
            cal_step = CAL_STEP_WHITE;
            break;

        case CAL_STEP_WHITE:
            cal_white_left  = ADC_Left_Det;
            cal_white_right = ADC_Right_Det;
            Emitter_On();
            cal_step = CAL_STEP_BLACK;
            break;

        case CAL_STEP_BLACK:
            cal_black_left  = ADC_Left_Det;
            cal_black_right = ADC_Right_Det;
            Compute_Calibration_Thresholds();
            Save_IR_Calibration_To_FRAM();
            P10_Notify_IR_Calibrated();
            Emitter_Off();
            cal_step = CAL_STEP_SUMMARY;
            break;

        case CAL_STEP_SUMMARY:
        default:
            Emitter_On();
            cal_step = CAL_STEP_LIVE;
            break;
    }
}

void Request_IR_Calibration_Step_Delayed(void)
{
    if (cal_step == CAL_STEP_SUMMARY)
    {
        ir_cal_delay_ticks = 0;
        Advance_Calibration_Step();
        Display_Trigger_Backlight();
        return;
    }
    if (ir_cal_delay_ticks > 0)
    {
        return; // Already counting down
    }
    ir_cal_delay_ticks = 300U; // 1.5s (300 x 5ms) hand-clearance delay
    ir_cal_last_tick   = time_ticks_5ms;
    Display_Trigger_Backlight();
}

//------------------------------------------------------------------------------
// Function: Request_IR_Calibration_Remote
// Description: Triggers a non-blocking remote IR capture after a 50ms LED
//              & photodiode settle delay so stale ADC samples are rejected.
// Inputs: cmd - IR_REMOTE_CMD_AMBIENT, _WHITE, or _BLACK
// Outputs: None
//------------------------------------------------------------------------------
void Request_IR_Calibration_Remote(unsigned char cmd)
{
    if (cmd == IR_REMOTE_CMD_AMBIENT)
    {
        Emitter_Off();
        ir_remote_cmd      = cmd;
        ir_cal_delay_ticks = IR_CAL_SETTLE_TICKS;
        ir_cal_last_tick   = time_ticks_5ms;
    }
    else if (cmd == IR_REMOTE_CMD_WHITE || cmd == IR_REMOTE_CMD_BLACK)
    {
        Emitter_On();
        ir_remote_cmd      = cmd;
        ir_cal_delay_ticks = IR_CAL_SETTLE_TICKS;
        ir_cal_last_tick   = time_ticks_5ms;
    }
    else
    {
        Cancel_IR_Calibration_Delay();
    }
    Display_Trigger_Backlight();
}

void Cancel_IR_Calibration_Delay(void)
{
    ir_cal_delay_ticks = 0;
    ir_remote_cmd      = IR_REMOTE_CMD_NONE;
}

void Run_IR_Cal_Tick(void)
{
    unsigned int now = time_ticks_5ms;
    unsigned int elapsed = now - ir_cal_last_tick;
    ir_cal_last_tick = now;

    if (ir_cal_delay_ticks == 0 || elapsed == 0)
    {
        return;
    }
    if (ir_cal_delay_ticks > elapsed)
    {
        ir_cal_delay_ticks -= elapsed;
    }
    else
    {
        ir_cal_delay_ticks = 0;
        if (ir_remote_cmd != IR_REMOTE_CMD_NONE)
        {
            unsigned int l_det = 0;
            unsigned int r_det = 0;
            unsigned char rc = ir_remote_cmd;
            ir_remote_cmd = IR_REMOTE_CMD_NONE;
            Get_Line_Sensors_Atomic(&l_det, &r_det);

            if (rc == IR_REMOTE_CMD_AMBIENT)
            {
                cal_ambient_left  = l_det;
                cal_ambient_right = r_det;
                Emitter_Off();
            }
            else if (rc == IR_REMOTE_CMD_WHITE)
            {
                cal_white_left  = l_det;
                cal_white_right = r_det;
                Compute_Calibration_Thresholds();
                Emitter_Off();
            }
            else if (rc == IR_REMOTE_CMD_BLACK)
            {
                cal_black_left  = l_det;
                cal_black_right = r_det;
                Compute_Calibration_Thresholds();
                Save_IR_Calibration_To_FRAM();
                if (ir_calibrated_flag)
                {
                    P10_Notify_IR_Calibrated();
                }
                Emitter_Off();
            }
            IoT_Request_Telemetry();
            Display_Trigger_Backlight();
            display_changed = TRUE;
        }
        else
        {
            Advance_Calibration_Step();
            Display_Trigger_Backlight();
            display_changed = TRUE;
        }
    }
}

//------------------------------------------------------------------------------
// Function: Get_Line_Sensors_Atomic
// Description: Atomically snapshots both left and right line detector readings
//              within a critical section, eliminating cross-channel sample skew
//              caused by ADC ISR preemption between detector readings.
//------------------------------------------------------------------------------
void Get_Line_Sensors_Atomic(unsigned int *left, unsigned int *right)
{
    unsigned int l, r;
    unsigned short sr = __get_SR_register();
    __bic_SR_register(GIE);
    l = ADC_Left_Det;
    r = ADC_Right_Det;
    __bis_SR_register(sr & GIE);

    if (left != 0)
    {
        *left = l;
    }
    if (right != 0)
    {
        *right = r;
    }
}

//------------------------------------------------------------------------------
// Function: Get_Battery_Voltage_Atomic
// Description: Atomically reads the EMA-filtered battery voltage.
//------------------------------------------------------------------------------
unsigned int Get_Battery_Voltage_Atomic(void)
{
    unsigned int v;
    unsigned short sr = __get_SR_register();
    __bic_SR_register(GIE);
    v = bat_voltage_hundredths;
    __bis_SR_register(sr & GIE);
    return v;
}

unsigned char Evaluate_Line_Position(void)
{
    unsigned int l_det, r_det;
    Get_Line_Sensors_Atomic(&l_det, &r_det);

    unsigned char left_black  = (l_det >= thresh_black_left);
    unsigned char right_black = (r_det >= thresh_black_right);
    unsigned char left_gray   = (l_det >= thresh_gray_left);
    unsigned char right_gray  = (r_det >= thresh_gray_right);

    if (left_black && right_black)
    {
        return LINE_CENTER;
    }
    else if (left_black)
    {
        return LINE_LEFT;
    }
    else if (right_black)
    {
        return LINE_RIGHT;
    }
    else if (left_gray)
    {
        return LINE_GRAY_LEFT;
    }
    else if (right_gray)
    {
        return LINE_GRAY_RIGHT;
    }
    else
    {
        return LINE_NONE;
    }
}
