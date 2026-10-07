//==============================================================================
// File Name:    Display.c
// Description:  LCD display buffer management, screen refresh coordination,
//               and live ADC / Project 6 sensor telemetry formatting.
//
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#include "Include/macros.h"
#include "Include/LCD.h"
#include "Include/functions.h"
#include "Include/sensor.h"
#include <string.h>

char display_line[4][11];
char *display[4];
volatile unsigned char display_changed       = FALSE;
volatile unsigned char update_display         = FALSE;
volatile unsigned int update_display_count    = STARTCOUNT;
volatile unsigned int Time_Sequence           = 0;
volatile char one_time                        = 0;

extern volatile char event;
extern unsigned int p6_state;

//------------------------------------------------------------------------------
// Function: Display_Text
// Description: Loads the default welcome / startup splash into the display buffer.
//------------------------------------------------------------------------------
void Display_Text(void)
{
    strcpy(display_line[LINE_1], " USCN P06 ");
    strcpy(display_line[LINE_2], "PRESS SW1 ");
    strcpy(display_line[LINE_3], "TO START  ");
    strcpy(display_line[LINE_4], "SW2:EM TOG");
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Update_Sensor_Display
// Description: Formats live analog readings (Thumbwheel, Left IR detector,
//              Right IR detector), IR Emitter status, and detected line state
//              into the LCD lines for real-time visual feedback and TA grading.
//------------------------------------------------------------------------------
void Update_Sensor_Display(void)
{
    char l_th, l_h, l_t, l_o;
    char r_th, r_h, r_t, r_o;
    unsigned char line_pos;

    // Convert Left Detector reading to 4 BCD ASCII characters
    HEXtoBCD(ADC_Left_Det);
    l_th = thousands;
    l_h  = hundreds;
    l_t  = tens;
    l_o  = ones;

    // Convert Right Detector reading to 4 BCD ASCII characters
    HEXtoBCD(ADC_Right_Det);
    r_th = thousands;
    r_h  = hundreds;
    r_t  = tens;
    r_o  = ones;

    // When vehicle is idle (manual TA inspection mode)
    if (event == NONE)
    {
        // Line 1: Emitter state and Thumbwheel value ("EM:ON xxxx" or "EM:OF xxxx")
        HEXtoBCD(ADC_Thumb);
        if (emitter_state == EMITTER_ON)
        {
            display_line[LINE_1][0] = 'E';
            display_line[LINE_1][1] = 'M';
            display_line[LINE_1][2] = ':';
            display_line[LINE_1][3] = 'O';
            display_line[LINE_1][4] = 'N';
            display_line[LINE_1][5] = ' ';
        }
        else
        {
            display_line[LINE_1][0] = 'E';
            display_line[LINE_1][1] = 'M';
            display_line[LINE_1][2] = ':';
            display_line[LINE_1][3] = 'O';
            display_line[LINE_1][4] = 'F';
            display_line[LINE_1][5] = ' ';
        }
        display_line[LINE_1][6] = thousands;
        display_line[LINE_1][7] = hundreds;
        display_line[LINE_1][8] = tens;
        display_line[LINE_1][9] = ones;
        display_line[LINE_1][LAST_CHAR_INDEX] = RESET_STATE;

        // Line 2: Left and Right Detector values ("LxxxxRyyyy")
        display_line[LINE_2][0] = 'L';
        display_line[LINE_2][1] = l_th;
        display_line[LINE_2][2] = l_h;
        display_line[LINE_2][3] = l_t;
        display_line[LINE_2][4] = l_o;
        display_line[LINE_2][5] = 'R';
        display_line[LINE_2][6] = r_th;
        display_line[LINE_2][7] = r_h;
        display_line[LINE_2][8] = r_t;
        display_line[LINE_2][9] = r_o;
        display_line[LINE_2][LAST_CHAR_INDEX] = RESET_STATE;

        // Line 3: Surface detection state
        line_pos = Evaluate_Line_Position();
        switch (line_pos)
        {
        case LINE_CENTER:
            strcpy(display_line[LINE_3], "BLACK LINE");
            break;
        case LINE_LEFT:
            strcpy(display_line[LINE_3], "  LINE L  ");
            break;
        case LINE_RIGHT:
            strcpy(display_line[LINE_3], "  LINE R  ");
            break;
        case LINE_NONE:
        default:
            strcpy(display_line[LINE_3], "  WHITE   ");
            break;
        }

        // Line 4: User prompt
        strcpy(display_line[LINE_4], "PRESS SW1 ");
        display_changed = TRUE;
    }
    else if (event == PROJECT6_RUN)
    {
        // During searching and pause states, display live readings on Line 3
        if ((p6_state == P6_SEARCH_LINE) || (p6_state == P6_LINE_DETECTED_STOP))
        {
            display_line[LINE_3][0] = 'L';
            display_line[LINE_3][1] = l_th;
            display_line[LINE_3][2] = l_h;
            display_line[LINE_3][3] = l_t;
            display_line[LINE_3][4] = l_o;
            display_line[LINE_3][5] = 'R';
            display_line[LINE_3][6] = r_th;
            display_line[LINE_3][7] = r_h;
            display_line[LINE_3][8] = r_t;
            display_line[LINE_3][9] = r_o;
            display_line[LINE_3][LAST_CHAR_INDEX] = RESET_STATE;
            display_changed = TRUE;
        }
        // Once stopped and aligned over the line, show values on Line 2
        else if (p6_state == P6_LINE_ALIGNED)
        {
            display_line[LINE_2][0] = 'L';
            display_line[LINE_2][1] = l_th;
            display_line[LINE_2][2] = l_h;
            display_line[LINE_2][3] = l_t;
            display_line[LINE_2][4] = l_o;
            display_line[LINE_2][5] = 'R';
            display_line[LINE_2][6] = r_th;
            display_line[LINE_2][7] = r_h;
            display_line[LINE_2][8] = r_t;
            display_line[LINE_2][9] = r_o;
            display_line[LINE_2][LAST_CHAR_INDEX] = RESET_STATE;
            display_changed = TRUE;
        }
    }
}

//------------------------------------------------------------------------------
// Function: Display_Process
// Description: Refreshes the physical LCD screen every 200ms when new data
//              is marked as changed, eliminating unnecessary redraw cycles.
//------------------------------------------------------------------------------
void Display_Process(void)
{
    if (update_display)
    {
        update_display = FALSE;
        if (display_changed)
        {
            display_changed = FALSE;
            Display_Update(RESET_STATE, RESET_STATE, RESET_STATE, RESET_STATE);
        }
    }
}

//------------------------------------------------------------------------------
// Function: Init_Display
// Description: Clears each display line buffer, sets line pointers, and
//              enables the display subsystem.
//------------------------------------------------------------------------------
void Init_Display(void)
{
    int col;

    for (col = RESET_STATE; col < MAX_CHARS; col++)
    {
        display_line[LINE_1][col] = BLANK_SPACE;
        display_line[LINE_2][col] = BLANK_SPACE;
        display_line[LINE_3][col] = BLANK_SPACE;
        display_line[LINE_4][col] = BLANK_SPACE;
    }

    // Set null terminators
    display_line[LINE_1][LAST_CHAR_INDEX] = RESET_STATE;
    display_line[LINE_2][LAST_CHAR_INDEX] = RESET_STATE;
    display_line[LINE_3][LAST_CHAR_INDEX] = RESET_STATE;
    display_line[LINE_4][LAST_CHAR_INDEX] = RESET_STATE;

    display[LINE_1] = &display_line[LINE_1][FIRST_CHAR];
    display[LINE_2] = &display_line[LINE_2][FIRST_CHAR];
    display[LINE_3] = &display_line[LINE_3][FIRST_CHAR];
    display[LINE_4] = &display_line[LINE_4][FIRST_CHAR];

    update_display = FALSE;
}
