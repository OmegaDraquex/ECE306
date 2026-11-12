//==============================================================================
// File Name: Display.c
// Description: LCD display buffer management, 200ms refresh coordination,
//              Project 09 ESP32-WROOM telemetry, Homework 09 scrolling menus,
//              and I2C sensor diagnostic screens.
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/LCD.h"
#include "Include/functions.h"
#include "Include/sensor.h"
#include "Include/test_modes.h"
#include "Include/bno055.h"
#include "Include/serial.h"
#include "Include/menus.h"
#include <string.h>

extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern char *display[DISPLAY_LINES];
extern volatile unsigned char display_changed;
extern volatile unsigned char update_display;
extern volatile unsigned int update_display_count;
extern volatile unsigned int Time_Sequence;
extern volatile char one_time;

volatile unsigned int backlight_timer_ticks = LCD_BACKLITE_TIMEOUT_TICKS;

//------------------------------------------------------------------------------
// Function: Display_Trigger_Backlight
// Description: Turns LCD backlight ON (25% dim PWM) and resets the 5.0s
//              inactivity auto-off timer. Safe to call from foreground or ISR.
//------------------------------------------------------------------------------
void Display_Trigger_Backlight(void)
{
    unsigned short sr = __get_SR_register();
    __bic_SR_register(GIE);
    backlight_timer_ticks = LCD_BACKLITE_TIMEOUT_TICKS;
    P6OUT |= LCD_BACKLITE;
    TB3CCR1 = LCD_BACKLITE_DIM;
    __bis_SR_register(sr & GIE);
}

//------------------------------------------------------------------------------
// Function: Display_Tick_Backlight
// Description: Advances the non-blocking backlight auto-off countdown cleanly
//              by elapsed 5ms ticks and turns PWM OFF when expired.
//------------------------------------------------------------------------------
void Display_Tick_Backlight(unsigned int elapsed_ticks)
{
    unsigned short sr = __get_SR_register();
    __bic_SR_register(GIE);
    if (backlight_timer_ticks > 0)
    {
        if (backlight_timer_ticks > elapsed_ticks)
        {
            backlight_timer_ticks -= elapsed_ticks;
        }
        else
        {
            backlight_timer_ticks = 0;
            TB3CCR1 = LCD_BACKLITE_OFF;
            P6OUT &= ~LCD_BACKLITE;
        }
    }
    __bis_SR_register(sr & GIE);
}

//------------------------------------------------------------------------------
// Function: Display_Text
// Description: Loads initial startup text into the LCD buffer based on the
//              selected Thumbwheel mode.
//------------------------------------------------------------------------------
void Display_Text(void)
{
    Test_Modes_Process_Display();
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Format_4Digits_At
// Description: Formats an integer (0..9999) into line_buf at start_col.
//------------------------------------------------------------------------------
void Format_4Digits_At(char *line_buf, unsigned char start_col, unsigned int value)
{
    HEXtoBCD((int)value);
    line_buf[start_col]         = thousands;
    line_buf[start_col + COL_1] = hundreds;
    line_buf[start_col + COL_2] = tens;
    line_buf[start_col + COL_3] = ones;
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
// Description: Refreshes display lines for the active Thumbwheel mode.
//------------------------------------------------------------------------------
void Update_Sensor_Display(void)
{
    Test_Modes_Process_Display();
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
    Display_Trigger_Backlight();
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
