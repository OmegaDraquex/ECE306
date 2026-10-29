//==============================================================================
// File Name: mock_lcd.c
// Description: Host mock implementation of LCD driver routines from LCD.obj.
//==============================================================================

#include "Include/macros.h"
#include <string.h>
#include <stdio.h>

char display_line[DISPLAY_LINES][MAX_CHARS];
char *display[DISPLAY_LINES];
volatile unsigned char display_changed = 0;
volatile unsigned char update_display = 0;
volatile unsigned int update_display_count = 0;

void Init_LCD(void)
{
    // Mock LCD initialization
}

void Display_Update(char p_L1, char p_L2, char p_L3, char p_L4)
{
    (void)p_L1;
    (void)p_L2;
    (void)p_L3;
    (void)p_L4;
}

void ClrDisplay(void)
{
    int line;
    for (line = 0; line < DISPLAY_LINES; line++)
    {
        memset(display_line[line], ' ', MAX_CHARS - 1);
        display_line[line][MAX_CHARS - 1] = '\0';
    }
}

void ClrDisplay_Buffer_0(void) { memset(display_line[0], ' ', MAX_CHARS - 1); display_line[0][MAX_CHARS - 1] = '\0'; }
void ClrDisplay_Buffer_1(void) { memset(display_line[1], ' ', MAX_CHARS - 1); display_line[1][MAX_CHARS - 1] = '\0'; }
void ClrDisplay_Buffer_2(void) { memset(display_line[2], ' ', MAX_CHARS - 1); display_line[2][MAX_CHARS - 1] = '\0'; }
void ClrDisplay_Buffer_3(void) { memset(display_line[3], ' ', MAX_CHARS - 1); display_line[3][MAX_CHARS - 1] = '\0'; }
void DisplayOnOff(char data) { (void)data; }
void Write_LCD_Ins(char instruction) { (void)instruction; }
void Write_LCD_Data(char data) { (void)data; }
