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

extern char display_line[4][11];
extern char *display[4];
extern volatile unsigned char display_changed;
extern volatile unsigned char update_display;
extern volatile unsigned int update_display_count;
extern volatile unsigned int Time_Sequence;
extern volatile char one_time;

extern volatile char event;
extern unsigned int p6_state;

//------------------------------------------------------------------------------
// Function: Display_Text
// Description: Loads the default welcome / startup splash into the display buffer.
//------------------------------------------------------------------------------
void Display_Text(void)
{
    strcpy(display_line[LINE_1], "  ECE 306 ");
    strcpy(display_line[LINE_2], "  HW 06   ");
    strcpy(display_line[LINE_3], "INTERRUPTS");
    strcpy(display_line[LINE_4], INITIAL_L4_DISPLAY);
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

    //--------------------------------------------------------------------------
    // Mode A: Vehicle is Idle (Manual TA Inspection & Calibration Mode)
    //--------------------------------------------------------------------------
    if (event == NONE)
    {
        // Line 1: Emitter state and Thumbwheel value ("EM:ON xxxx" or "EM:OF xxxx")
        HEXtoBCD(ADC_Thumb);
        if (emitter_state == EMITTER_ON)
        {
            display_line[LINE_1][0]           = 'E';
            display_line[LINE_1][POS_L_THOU]  = 'M';
            display_line[LINE_1][POS_L_HUND]  = ':';
            display_line[LINE_1][POS_L_TENS]  = 'O';
            display_line[LINE_1][POS_L_ONES]  = 'N';
            display_line[LINE_1][POS_R_LABEL] = ' ';
        }
        else
        {
            display_line[LINE_1][0]           = 'E';
            display_line[LINE_1][POS_L_THOU]  = 'M';
            display_line[LINE_1][POS_L_HUND]  = ':';
            display_line[LINE_1][POS_L_TENS]  = 'O';
            display_line[LINE_1][POS_L_ONES]  = 'F';
            display_line[LINE_1][POS_R_LABEL] = ' ';
        }
        display_line[LINE_1][POS_R_THOU]      = thousands;
        display_line[LINE_1][POS_R_HUND]      = hundreds;
        display_line[LINE_1][POS_R_TENS]      = tens;
        display_line[LINE_1][POS_R_ONES]      = ones;
        display_line[LINE_1][LAST_CHAR_INDEX] = RESET_STATE;

        // Line 2: Left and Right Detector values ("LxxxxRyyyy")
        display_line[LINE_2][POS_L_LABEL]     = 'L';
        display_line[LINE_2][POS_L_THOU]      = l_th;
        display_line[LINE_2][POS_L_HUND]      = l_h;
        display_line[LINE_2][POS_L_TENS]      = l_t;
        display_line[LINE_2][POS_L_ONES]      = l_o;
        display_line[LINE_2][POS_R_LABEL]     = 'R';
        display_line[LINE_2][POS_R_THOU]      = r_th;
        display_line[LINE_2][POS_R_HUND]      = r_h;
        display_line[LINE_2][POS_R_TENS]      = r_t;
        display_line[LINE_2][POS_R_ONES]      = r_o;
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
    //--------------------------------------------------------------------------
    // Mode B: Autonomous Project 6 Circle Intercept Run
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

            // Line 3: Live sensor readings ("LxxxxRyyyy")
            display_line[LINE_3][POS_L_LABEL]     = 'L';
            display_line[LINE_3][POS_L_THOU]      = l_th;
            display_line[LINE_3][POS_L_HUND]      = l_h;
            display_line[LINE_3][POS_L_TENS]      = l_t;
            display_line[LINE_3][POS_L_ONES]      = l_o;
            display_line[LINE_3][POS_R_LABEL]     = 'R';
            display_line[LINE_3][POS_R_THOU]      = r_th;
            display_line[LINE_3][POS_R_HUND]      = r_h;
            display_line[LINE_3][POS_R_TENS]      = r_t;
            display_line[LINE_3][POS_R_ONES]      = r_o;
            display_line[LINE_3][LAST_CHAR_INDEX] = RESET_STATE;

            strcpy(display_line[LINE_4], "FORWARD   ");
            break;

        case P6_LINE_DETECTED_STOP:
            // Required by Carlson rubric: "Black Line" & "Detected"
            strcpy(display_line[LINE_1], "PROJECT 06");
            strcpy(display_line[LINE_2], "BLACK LINE");
            strcpy(display_line[LINE_3], " DETECTED ");
            strcpy(display_line[LINE_4], "STOP 3-5S ");
            break;

        case P6_ALIGN_TURN_1:
            strcpy(display_line[LINE_1], "PROJECT 06");
            strcpy(display_line[LINE_2], "ALIGNING  ");
            strcpy(display_line[LINE_3], "SWEEP PAST");
            strcpy(display_line[LINE_4], " TURN 1   ");
            break;
        case P6_LINE_WALK:
            strcpy(display_line[LINE_1], "PROJECT 06");
            strcpy(display_line[LINE_2], "WALKING   ");
            strcpy(display_line[LINE_3], "TRACK LINE");
            strcpy(display_line[LINE_4], "ALIGNING  ");
            break;



        case P6_LINE_ALIGNED:
        default:
            strcpy(display_line[LINE_1], "PROJECT 06");

            // Required by Carlson rubric: display values of being over the black line
            display_line[LINE_2][POS_L_LABEL]     = 'L';
            display_line[LINE_2][POS_L_THOU]      = l_th;
            display_line[LINE_2][POS_L_HUND]      = l_h;
            display_line[LINE_2][POS_L_TENS]      = l_t;
            display_line[LINE_2][POS_L_ONES]      = l_o;
            display_line[LINE_2][POS_R_LABEL]     = 'R';
            display_line[LINE_2][POS_R_THOU]      = r_th;
            display_line[LINE_2][POS_R_HUND]      = r_h;
            display_line[LINE_2][POS_R_TENS]      = r_t;
            display_line[LINE_2][POS_R_ONES]      = r_o;
            display_line[LINE_2][LAST_CHAR_INDEX] = RESET_STATE;

            strcpy(display_line[LINE_3], "BLACK LINE");
            strcpy(display_line[LINE_4], " ALIGNED  ");
            break;
        }
        display_changed = TRUE;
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
    unsigned int col;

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
