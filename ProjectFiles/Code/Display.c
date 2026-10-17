//==============================================================================
// File Name: Display.c
// Description: LCD display buffer management, 200ms refresh coordination,
//              calibration wizard telemetry, Thumbwheel page inspection
//              (Live, Ambient/White, Black/Thresholds), Project 7 motion
//              state display ("Waiting", "Intercept", "Turning", "Circling",
//              "Stopped"), and 0.2-second run clock ("TIME xxx.x" up to 999.8s).
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "Include/macros.h"
#include "Include/LCD.h"
#include "Include/functions.h"
#include "Include/sensor.h"
#include <string.h>

extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern char *display[DISPLAY_LINES];
extern volatile unsigned char display_changed;
extern volatile unsigned char update_display;
extern volatile unsigned int update_display_count;
extern volatile unsigned int Time_Sequence;
extern volatile char one_time;

extern volatile char event;
extern volatile unsigned char p6_state;
extern volatile unsigned char p7_state;
extern volatile unsigned int p7_time_tenths;
extern volatile unsigned int circle_lap_ticks;

//------------------------------------------------------------------------------
// Function: Display_Text
// Description: Loads the default Project 7 startup splash into the LCD buffer.
// Inputs: None
// Outputs: None
// Globals: display_line, display_changed
//------------------------------------------------------------------------------
void Display_Text(void)
{
    strcpy(display_line[LINE_1], "PROJECT 07");
    strcpy(display_line[LINE_2], "SW2:CALIB ");
    strcpy(display_line[LINE_3], "SW1:START ");
    strcpy(display_line[LINE_4], "TIME 000.0");
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Format_4Digits_At
// Description: Converts an unsigned integer (0..9999) via HEXtoBCD and writes
//              the 4 ASCII characters into line_buf starting at start_col.
// Inputs: line_buf  - Target 11-byte LCD line buffer
//         start_col - Starting column index (0..6)
//         value     - Unsigned integer to format
// Outputs: None
// Globals: thousands, hundreds, tens, ones
//------------------------------------------------------------------------------
void Format_4Digits_At(char *line_buf, unsigned char start_col, unsigned int value)
{
    HEXtoBCD((int)value);
    line_buf[start_col]                     = thousands;
    line_buf[start_col + COL_1]             = hundreds;
    line_buf[start_col + COL_2]             = tens;
    line_buf[start_col + COL_3]             = ones;
}

//------------------------------------------------------------------------------
// Function: Format_Timer_Line
// Description: Formats the Project 7 0.2-second run clock into a 10-character
//              LCD line as "TIME xxx.x" (from "TIME 000.0" up to "TIME 999.8").
// Inputs: line_buf   - Target 11-byte LCD line buffer
//         tenths_sec - Elapsed time in tenths of a second (0..9998)
// Outputs: None
// Globals: thousands, hundreds, tens, ones
//------------------------------------------------------------------------------
void Format_Timer_Line(char *line_buf, unsigned int tenths_sec)
{
    HEXtoBCD((int)tenths_sec);
    line_buf[COL_0] = 'T';
    line_buf[COL_1] = 'I';
    line_buf[COL_2] = 'M';
    line_buf[COL_3] = 'E';
    line_buf[COL_4] = BLANK_SPACE;
    line_buf[COL_5] = thousands;     // Hundreds of seconds ('0'..'9')
    line_buf[COL_6] = hundreds;      // Tens of seconds ('0'..'9')
    line_buf[COL_7] = tens;          // Ones of seconds ('0'..'9')
    line_buf[COL_8] = DECIMAL_POINT; // '.'
    line_buf[COL_9] = ones;          // Tenths of a second ('0','2','4','6','8')
    line_buf[LAST_CHAR_INDEX] = NULL_CHAR;
}

//------------------------------------------------------------------------------
// Function: Update_Sensor_Display
// Description: Formats live ADC readings, calibration wizard screens,
//              Thumbwheel-selectable calibration inspection pages, and
//              Project 7 motion states + 0.2s clock into the LCD buffers.
// Inputs: None
// Outputs: None
// Globals: event, cal_step, ADC_Thumb, ADC_Left_Det, ADC_Right_Det,
//          cal_ambient_left, cal_ambient_right, cal_white_left,
//          cal_white_right, cal_black_left, cal_black_right,
//          thresh_black_left, thresh_black_right, p7_state, p7_time_tenths,
//          circle_lap_ticks, display_line, display_changed
//------------------------------------------------------------------------------
void Update_Sensor_Display(void)
{
    unsigned char line_pos;

    //--------------------------------------------------------------------------
    // Mode A: Vehicle is Idle (Calibration Wizard & Thumbwheel Inspection)
    //--------------------------------------------------------------------------
    if (event == NONE)
    {
        switch (cal_step)
        {
            // Step 1: Ambient IR Calibration (Emitter OFF)
            case CAL_STEP_AMBIENT:
                strcpy(display_line[LINE_1], "CAL:AMBIEN");
                strcpy(display_line[LINE_2], "EMITTER:OF");
                display_line[LINE_3][POS_L_LABEL] = 'L';
                Format_4Digits_At(display_line[LINE_3], POS_L_THOU, ADC_Left_Det);
                display_line[LINE_3][POS_R_LABEL] = 'R';
                Format_4Digits_At(display_line[LINE_3], POS_R_THOU, ADC_Right_Det);
                display_line[LINE_3][LAST_CHAR_INDEX] = NULL_CHAR;
                strcpy(display_line[LINE_4], "SW2->WHITE");
                break;

            // Step 2: White Paper Calibration (Emitter ON)
            case CAL_STEP_WHITE:
                strcpy(display_line[LINE_1], "CAL:WHITE ");
                strcpy(display_line[LINE_2], "EMITTER:ON");
                display_line[LINE_3][POS_L_LABEL] = 'L';
                Format_4Digits_At(display_line[LINE_3], POS_L_THOU, ADC_Left_Det);
                display_line[LINE_3][POS_R_LABEL] = 'R';
                Format_4Digits_At(display_line[LINE_3], POS_R_THOU, ADC_Right_Det);
                display_line[LINE_3][LAST_CHAR_INDEX] = NULL_CHAR;
                strcpy(display_line[LINE_4], "SW2->BLACK");
                break;

            // Step 3: Black Line Calibration (Emitter ON)
            case CAL_STEP_BLACK:
                strcpy(display_line[LINE_1], "CAL:BLACK ");
                strcpy(display_line[LINE_2], "EMITTER:ON");
                display_line[LINE_3][POS_L_LABEL] = 'L';
                Format_4Digits_At(display_line[LINE_3], POS_L_THOU, ADC_Left_Det);
                display_line[LINE_3][POS_R_LABEL] = 'R';
                Format_4Digits_At(display_line[LINE_3], POS_R_THOU, ADC_Right_Det);
                display_line[LINE_3][LAST_CHAR_INDEX] = NULL_CHAR;
                strcpy(display_line[LINE_4], "SW2->SAVE ");
                break;

            // Step 4 & Step 0: Live View & Thumbwheel-Selectable Calibration Pages
            case CAL_STEP_SUMMARY:
            case CAL_STEP_LIVE:
            default:
                // Use Thumbwheel to let TA inspect all 3 calibrated values & thresholds
                if (ADC_Thumb <= THUMB_PAGE_1_MAX)
                {
                    // Page 1 (Thumbwheel Low): Live Emitter, Thumbwheel, L/R Detectors, Surface
                    if (emitter_state == EMITTER_ON)
                    {
                        strcpy(display_line[LINE_1], "EM:ON     ");
                    }
                    else
                    {
                        strcpy(display_line[LINE_1], "EM:OF     ");
                    }
                    Format_4Digits_At(display_line[LINE_1], POS_R_THOU, ADC_Thumb);
                    display_line[LINE_1][LAST_CHAR_INDEX] = NULL_CHAR;

                    display_line[LINE_2][POS_L_LABEL] = 'L';
                    Format_4Digits_At(display_line[LINE_2], POS_L_THOU, ADC_Left_Det);
                    display_line[LINE_2][POS_R_LABEL] = 'R';
                    Format_4Digits_At(display_line[LINE_2], POS_R_THOU, ADC_Right_Det);
                    display_line[LINE_2][LAST_CHAR_INDEX] = NULL_CHAR;

                    line_pos = Evaluate_Line_Position();
                    switch (line_pos)
                    {
                        case LINE_CENTER:
                            strcpy(display_line[LINE_3], "BLACK LINE");
                            break;
                        case LINE_LEFT:
                            strcpy(display_line[LINE_3], "BLACK LEFT");
                            break;
                        case LINE_RIGHT:
                            strcpy(display_line[LINE_3], "BLACK RGHT");
                            break;
                        case LINE_GRAY_LEFT:
                        case LINE_GRAY_RIGHT:
                            strcpy(display_line[LINE_3], "GRAY EDGE ");
                            break;
                        case LINE_NONE:
                        default:
                            strcpy(display_line[LINE_3], "  WHITE   ");
                            break;
                    }
                    Format_Battery_Line(display_line[LINE_4], bat_voltage_hundredths);
                }
                else if (ADC_Thumb <= THUMB_PAGE_2_MAX)
                {
                    // Page 2 (Thumbwheel Mid): Stored Ambient & White Calibrations
                    strcpy(display_line[LINE_1], "AMB & WHT ");
                    display_line[LINE_2][POS_L_LABEL] = 'A';
                    Format_4Digits_At(display_line[LINE_2], POS_L_THOU, cal_ambient_left);
                    display_line[LINE_2][POS_R_LABEL] = 'A';
                    Format_4Digits_At(display_line[LINE_2], POS_R_THOU, cal_ambient_right);
                    display_line[LINE_2][LAST_CHAR_INDEX] = NULL_CHAR;

                    display_line[LINE_3][POS_L_LABEL] = 'W';
                    Format_4Digits_At(display_line[LINE_3], POS_L_THOU, cal_white_left);
                    display_line[LINE_3][POS_R_LABEL] = 'W';
                    Format_4Digits_At(display_line[LINE_3], POS_R_THOU, cal_white_right);
                    display_line[LINE_3][LAST_CHAR_INDEX] = NULL_CHAR;

                    strcpy(display_line[LINE_4], "SW1:START ");
                }
                else
                {
                    // Page 3 (Thumbwheel High): Stored Black & Calculated Thresholds
                    strcpy(display_line[LINE_1], "BLK & THRS");
                    display_line[LINE_2][POS_L_LABEL] = 'B';
                    Format_4Digits_At(display_line[LINE_2], POS_L_THOU, cal_black_left);
                    display_line[LINE_2][POS_R_LABEL] = 'B';
                    Format_4Digits_At(display_line[LINE_2], POS_R_THOU, cal_black_right);
                    display_line[LINE_2][LAST_CHAR_INDEX] = NULL_CHAR;

                    display_line[LINE_3][POS_L_LABEL] = 'T';
                    Format_4Digits_At(display_line[LINE_3], POS_L_THOU, thresh_black_left);
                    display_line[LINE_3][POS_R_LABEL] = 'T';
                    Format_4Digits_At(display_line[LINE_3], POS_R_THOU, thresh_black_right);
                    display_line[LINE_3][LAST_CHAR_INDEX] = NULL_CHAR;

                    strcpy(display_line[LINE_4], "SW1:START ");
                }
                break;
        }
        display_changed = TRUE;
    }
    //--------------------------------------------------------------------------
    // Mode B: Project 7 Autonomous Black Line Navigation Run
    //--------------------------------------------------------------------------
    else if (event == PROJECT7_RUN)
    {
        // Line 1: Required Project 7 Motion State ("Waiting", "Intercept",
        //         "Turning", "Circling", "Stopped")
        switch (p7_state)
        {
            case P7_WAITING_START:
            case P7_WAIT_AT_LINE:
                strcpy(display_line[LINE_1], "Waiting   ");
                break;

            case P7_INTERCEPTING:
            case P7_BRAKE_PULSE:
                strcpy(display_line[LINE_1], "Intercept ");
                break;

            case P7_TURNING_INIT:
            case P7_STEP_OUTER_WHEEL:
            case P7_STEP_INNER_WHEEL:
            case P7_OFFLINE_DEADTIME:
            case P7_TURN_INTO_CENTER:
            case P7_EXIT_DRIVE_DEADTIME:
            case P7_DRIVE_INTO_CENTER:
                strcpy(display_line[LINE_1], "Turning   ");
                break;

            case P7_CIRCLING:
                strcpy(display_line[LINE_1], "Circling  ");
                break;

            case P7_STOPPED:
            case P7_IDLE:
            default:
                strcpy(display_line[LINE_1], "Stopped   ");
                break;
        }

        // Line 2: Live Left and Right Detector ADC Values ("LxxxxRyyyy")
        display_line[LINE_2][POS_L_LABEL] = 'L';
        Format_4Digits_At(display_line[LINE_2], POS_L_THOU, ADC_Left_Det);
        display_line[LINE_2][POS_R_LABEL] = 'R';
        Format_4Digits_At(display_line[LINE_2], POS_R_THOU, ADC_Right_Det);
        display_line[LINE_2][LAST_CHAR_INDEX] = NULL_CHAR;

        // Line 3: Lap Counter & Threshold Telemetry
        if (p7_state == P7_CIRCLING)
        {
            if (circle_lap_ticks < P7_SINGLE_LAP_TICKS)
            {
                strcpy(display_line[LINE_3], "LAP 1 OF 2");
            }
            else
            {
                strcpy(display_line[LINE_3], "LAP 2 OF 2");
            }
        }
        else if (p7_state == P7_STOPPED)
        {
            strcpy(display_line[LINE_3], "2 LAPS END");
        }
        else
        {
            display_line[LINE_3][POS_L_LABEL] = 'T';
            Format_4Digits_At(display_line[LINE_3], POS_L_THOU, thresh_black_left);
            display_line[LINE_3][POS_R_LABEL] = 'T';
            Format_4Digits_At(display_line[LINE_3], POS_R_THOU, thresh_black_right);
            display_line[LINE_3][LAST_CHAR_INDEX] = NULL_CHAR;
        }

        // Line 4: Required 0.2-Second Clock ("TIME xxx.x", up to 999.8s)
        Format_Timer_Line(display_line[LINE_4], p7_time_tenths);

        display_changed = TRUE;
    }
    //--------------------------------------------------------------------------
    // Mode C: Project 6 Autonomous Sequence (Retained)
    //--------------------------------------------------------------------------
    else if (event == PROJECT6_RUN)
    {
        switch (p6_state)
        {
            case P6_START_DELAY:
                strcpy(display_line[LINE_1], "PROJECT 06");
                strcpy(display_line[LINE_2], "START IN  ");
                strcpy(display_line[LINE_3], "  1 SEC   ");
                strcpy(display_line[LINE_4], "WAITING...");
                break;

            case P6_SEARCH_LINE:
                strcpy(display_line[LINE_1], "PROJECT 06");
                strcpy(display_line[LINE_2], "SEARCHING ");
                display_line[LINE_3][POS_L_LABEL] = 'L';
                Format_4Digits_At(display_line[LINE_3], POS_L_THOU, ADC_Left_Det);
                display_line[LINE_3][POS_R_LABEL] = 'R';
                Format_4Digits_At(display_line[LINE_3], POS_R_THOU, ADC_Right_Det);
                display_line[LINE_3][LAST_CHAR_INDEX] = NULL_CHAR;
                strcpy(display_line[LINE_4], "FORWARD   ");
                break;

            case P6_LINE_DETECTED_STOP:
                strcpy(display_line[LINE_1], "PROJECT 06");
                strcpy(display_line[LINE_2], "BLACK LINE");
                strcpy(display_line[LINE_3], " DETECTED ");
                strcpy(display_line[LINE_4], "STOP 3-5S ");
                break;

            case P6_STEP_OUTER_WHEEL:
            case P6_STEP_INNER_WHEEL:
                strcpy(display_line[LINE_1], "PROJECT 06");
                strcpy(display_line[LINE_2], "ALIGNING  ");
                strcpy(display_line[LINE_3], "TRACK LINE");
                strcpy(display_line[LINE_4], "TURNING   ");
                break;

            case P6_LINE_ALIGNED:
            default:
                strcpy(display_line[LINE_1], "PROJECT 06");
                display_line[LINE_2][POS_L_LABEL] = 'L';
                Format_4Digits_At(display_line[LINE_2], POS_L_THOU, ADC_Left_Det);
                display_line[LINE_2][POS_R_LABEL] = 'R';
                Format_4Digits_At(display_line[LINE_2], POS_R_THOU, ADC_Right_Det);
                display_line[LINE_2][LAST_CHAR_INDEX] = NULL_CHAR;
                strcpy(display_line[LINE_3], "BLACK LINE");
                strcpy(display_line[LINE_4], " ALIGNED  ");
                break;
        }
        display_changed = TRUE;
    }
}

//------------------------------------------------------------------------------
// Function: Display_Process
// Description: Pushes display buffer changes to the physical DOGS104 LCD at
//              200 ms intervals (gated by update_display from Timer0_B0_ISR).
// Inputs: None
// Outputs: None
// Globals: update_display, display_changed
//------------------------------------------------------------------------------
void Display_Process(void)
{
    if (update_display)
    {
        update_display = FALSE;
        Update_Sensor_Display(); // Only format BCD & strings once every 200ms!
        if (display_changed)
        {
            display_changed = FALSE;
            Display_Update(RESET_STATE, RESET_STATE, RESET_STATE, RESET_STATE);
        }
    }
}

//------------------------------------------------------------------------------
// Function: Init_Display
// Description: Clears all four LCD line buffers, sets null terminators, and
//              initializes line pointers.
// Inputs: None
// Outputs: None
// Globals: display_line, display, update_display
//------------------------------------------------------------------------------
void Init_Display(void)
{
    unsigned int col;

    for (col = RESET_STATE; col < MAX_CHARS; col++)
    {
        display_line[LINE_1][col] = BLANK_SPACE;
        display_line[LINE_2][col] = BLANK_SPACE;
        display_line[LINE_3][col] = BLANK_SPACE;
        display_line[LINE_4][col] = BLANK_SPACE;
    }

    display_line[LINE_1][LAST_CHAR_INDEX] = NULL_CHAR;
    display_line[LINE_2][LAST_CHAR_INDEX] = NULL_CHAR;
    display_line[LINE_3][LAST_CHAR_INDEX] = NULL_CHAR;
    display_line[LINE_4][LAST_CHAR_INDEX] = NULL_CHAR;

    display[LINE_1] = &display_line[LINE_1][FIRST_CHAR];
    display[LINE_2] = &display_line[LINE_2][FIRST_CHAR];
    display[LINE_3] = &display_line[LINE_3][FIRST_CHAR];
    display[LINE_4] = &display_line[LINE_4][FIRST_CHAR];

    update_display = FALSE;
}

//------------------------------------------------------------------------------
// Function: Format_Battery_Line
// Description: Formats battery hundredths (e.g. 815) into "BAT  8.15V"
//------------------------------------------------------------------------------
void Format_Battery_Line(char *line_buf, unsigned int hundredths_val)
{
    HEXtoBCD((int)hundredths_val);
    line_buf[COL_0] = 'B';
    line_buf[COL_1] = 'A';
    line_buf[COL_2] = 'T';
    line_buf[COL_3] = BLANK_SPACE;
    line_buf[COL_4] = BLANK_SPACE;
    line_buf[COL_5] = hundreds;      // '8'
    line_buf[COL_6] = DECIMAL_POINT; // '.'
    line_buf[COL_7] = tens;          // '1'
    line_buf[COL_8] = ones;          // '5'
    line_buf[COL_9] = 'V';
    line_buf[LAST_CHAR_INDEX] = NULL_CHAR;
}
