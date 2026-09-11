//==============================================================================
// File Name:    Display.c
// Description:  Source file containing LCD text formatting, display buffer management, and screen update processing routines.
//
// Author:       Anthony Bianchi
// Date:         September 2026
// Built with:   Code Composer Studio v12+
// Globals:      None
//==============================================================================
#include "Include/macros.h"
#include "Include/LCD.h"
#include "Include/functions.h"


extern char display_line[4][11];
extern char *display[4];
unsigned char display_mode;
extern volatile unsigned char display_changed;
extern volatile unsigned char update_display;
extern volatile unsigned int update_display_count;

void Display_Text(void)
{
  //  Place the contents of what you want on the display, in between the quotes
  // Limited to 10 characters per line
  strcpy(display_line[0], "   USCN   ");
  strcpy(display_line[1], " KCAPFLOW ");
  strcpy(display_line[2], "  603ECE  ");
  strcpy(display_line[3], "  O/I PG  ");
  display_changed = TRUE;
  //  Display_Update(0,0,0,0);
}
void Display_Process(void)
{
  if (update_display)
  {
    update_display = 0;
    if (display_changed)
    {
      display_changed = 0;
      Display_Update(0, 0, 0, 0);
    }
  }
}

void Init_Display(void)
{
  //------------------------------------------------------------------------------

  int i;
  for (i = 0; i < 11; i++)
  {
    display_line[0][i] = RESET_STATE;
    display_line[1][i] = RESET_STATE;
    display_line[2][i] = RESET_STATE;
    display_line[3][i] = RESET_STATE;
  }
  display_line[0][10] = 0;
  display_line[1][10] = 0;
  display_line[2][10] = 0;
  display_line[3][10] = 0;

  display[0] = &display_line[0][0];
  display[1] = &display_line[1][0];
  display[2] = &display_line[2][0];
  display[3] = &display_line[3][0];
  update_display = 0;

  // Interrupts are disabled by default, enable them.
  enable_interrupts();
  //------------------------------------------------------------------------------
}
