//==============================================================================
// File Name: Display.c
// Description: LCD display buffer management, 200ms refresh coordination,
//              Project 8 Thumbwheel multi-mode telemetry (IMU smooth circle,
//              straight-line multi-speed, safe voltage calibrator), Project 7
//              navigation telemetry, and 0.2s run clock.
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "Include/macros.h"
#include "Include/LCD.h"
#include "Include/functions.h"
#include "Include/sensor.h"
#include "Include/test_modes.h"
#include "Include/bno055.h"
#include <string.h>

extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern char *display[DISPLAY_LINES];
extern volatile unsigned char display_changed;
extern volatile unsigned char update_display;
extern volatile unsigned int update_display_count;
extern volatile unsigned int Time_Sequence;
extern volatile char one_time;

extern volatile char event;
extern volatile unsigned char p7_state;
extern volatile unsigned int p7_time_tenths;
extern volatile unsigned int circle_lap_ticks;

//------------------------------------------------------------------------------
// Function: Display_Text
// Description: Loads default startup text into the LCD buffer.
//------------------------------------------------------------------------------
void Display_Text(void)
{
    strcpy(display_line[LINE_1], "PROJECT 08");
    strcpy(display_line[LINE_2], "THUMB:MODE");
    strcpy(display_line[LINE_3], "SW1: START");
    strcpy(display_line[LINE_4], "TIME 000.0");
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Format_4Digits_At
// Description: Formats an integer (0..9999) into line_buf at start_col.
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
// Description: Formats the 0.2-second run clock into "TIME xxx.x".
//------------------------------------------------------------------------------
void Format_Timer_Line(char *line_buf, unsigned int tenths_sec)
{
    HEXtoBCD((int)tenths_sec);
    line_buf[COL_0] = 'T';
    line_buf[COL_1] = 'I';
    line_buf[COL_2] = 'M';
    line_buf[COL_3] = 'E';
    line_buf[COL_4] = BLANK_SPACE;
    line_buf[COL_5] = thousands;
    line_buf[COL_6] = hundreds;
    line_buf[COL_7] = tens;
    line_buf[COL_8] = DECIMAL_POINT;
    line_buf[COL_9] = ones;
    line_buf[LAST_CHAR_INDEX] = NULL_CHAR;
}

//------------------------------------------------------------------------------
// Function: Update_Sensor_Display
// Description: Refreshes display lines for active test modes, calibration
//              wizard, or Project 7 autonomous navigation.
//------------------------------------------------------------------------------
void Update_Sensor_Display(void)
{
    unsigned char mode;

    // Check if a Thumbwheel test mode is active or being previewed
    mode = Get_Selected_Test_Mode();
    if (test_mode_running || (mode != TEST_MODE_PROJ7_ORIGINAL))
    {
        Test_Modes_Process_Display();
        return;
    }

    //--------------------------------------------------------------------------
    // Mode 4: Original Project 7 Navigation & Calibration Wizard
    //--------------------------------------------------------------------------
    if (event == NONE)
    {
        switch (cal_step)
        {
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

            case CAL_STEP_SUMMARY:
            case CAL_STEP_LIVE:
            default:
                strcpy(display_line[LINE_1], "MODE 4:P07");
                display_line[LINE_2][POS_L_LABEL] = 'L';
                Format_4Digits_At(display_line[LINE_2], POS_L_THOU, ADC_Left_Det);
                display_line[LINE_2][POS_R_LABEL] = 'R';
                Format_4Digits_At(display_line[LINE_2], POS_R_THOU, ADC_Right_Det);
                display_line[LINE_2][LAST_CHAR_INDEX] = NULL_CHAR;
                Format_Battery_Line(display_line[LINE_3], bat_voltage_hundredths);
                strcpy(display_line[LINE_4], "SW1:START ");
                break;
        }
        display_changed = TRUE;
    }
    else if (event == PROJECT7_RUN)
    {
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

        display_line[LINE_2][POS_L_LABEL] = 'L';
        Format_4Digits_At(display_line[LINE_2], POS_L_THOU, ADC_Left_Det);
        display_line[LINE_2][POS_R_LABEL] = 'R';
        Format_4Digits_At(display_line[LINE_2], POS_R_THOU, ADC_Right_Det);
        display_line[LINE_2][LAST_CHAR_INDEX] = NULL_CHAR;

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

        Format_Timer_Line(display_line[LINE_4], p7_time_tenths);
        display_changed = TRUE;
    }
}

void Display_Process(void)
{
    if (update_display)
    {
        update_display = FALSE;
        Update_Sensor_Display();
        if (display_changed)
        {
            display_changed = FALSE;
            Display_Update(RESET_STATE, RESET_STATE, RESET_STATE, RESET_STATE);
        }
    }
}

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

void Format_Battery_Line(char *line_buf, unsigned int hundredths_val)
{
    HEXtoBCD((int)hundredths_val);
    line_buf[COL_0] = 'B';
    line_buf[COL_1] = 'A';
    line_buf[COL_2] = 'T';
    line_buf[COL_3] = BLANK_SPACE;
    line_buf[COL_4] = BLANK_SPACE;
    line_buf[COL_5] = hundreds;
    line_buf[COL_6] = DECIMAL_POINT;
    line_buf[COL_7] = tens;
    line_buf[COL_8] = ones;
    line_buf[COL_9] = 'V';
    line_buf[LAST_CHAR_INDEX] = NULL_CHAR;
}
