//==============================================================================
// File Name:    Display.c
// Description:  Source file containing LCD text formatting, display buffer management, and screen update processing routines.
//
// Author:       Anthony Bianchi
// Date:         September 2026
// Built with:   Code Composer Studio v12+
// Globals:      display_line, display, display_changed, update_display, update_display_count, Time_Sequence, one_time
//==============================================================================

//------------------------------------------------------------------------------
// Utilization
//------------------------------------------------------------------------------
// Display_Text   - loads the startup strings into the LCD buffer.
// Display_Process - refreshes the LCD only when the update flag is set.
// Init_Display   - clears the display buffers and prepares line pointers.
//------------------------------------------------------------------------------

#include "Include/macros.h"
#include "Include/LCD.h"
#include "Include/functions.h"
#include <string.h>

extern char display_line[4][11];
extern char *display[4];
extern volatile unsigned char display_changed;
extern volatile unsigned char update_display;
extern volatile unsigned int update_display_count;
extern volatile unsigned int Time_Sequence;
extern volatile char one_time;

//------------------------------------------------------------------------------
// Function: Display_Text
// Description: Loads the startup text strings into the display buffer and marks
//              the screen as needing an update so the LCD reflects the current
//              application status.
// Parameters: None
// Returns: None
//------------------------------------------------------------------------------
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

//------------------------------------------------------------------------------
// Function: Display_Process
// Description: Checks whether the display update flag has been set and, if so,
//              refreshes the LCD once while clearing the trigger to avoid
//              redundant redraw cycles.
// Parameters: None
// Returns: None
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
// Description: Clears each LCD line buffer, initializes the line pointers used by
//              the display driver, and enables the display update mechanism for
//              subsequent screen writes.
// Parameters: None
// Returns: None
//------------------------------------------------------------------------------
void Init_Display(void)
{
  int i;

  // Start at RESET_STATE (0) and loop until MAX_CHARS (11)
  for (i = RESET_STATE; i < MAX_CHARS; i++)
  {
    display_line[0][i] = BLANK_SPACE;
    display_line[1][i] = BLANK_SPACE;
    display_line[2][i] = BLANK_SPACE;
    display_line[3][i] = BLANK_SPACE;
  }

  // Set the null terminator using LAST_CHAR_INDEX (10) and RESET_STATE (0)
  display_line[0][LAST_CHAR_INDEX] = RESET_STATE;
  display_line[1][LAST_CHAR_INDEX] = RESET_STATE;
  display_line[2][LAST_CHAR_INDEX] = RESET_STATE;
  display_line[3][LAST_CHAR_INDEX] = RESET_STATE;

  display[0] = &display_line[0][0];
  display[1] = &display_line[1][0];
  display[2] = &display_line[2][0];
  display[3] = &display_line[3][0];

  update_display = RESET_STATE;

  // Interrupts are disabled by default, enable them.
  enable_interrupts();
}

