//==============================================================================
// File Name: menus.c
// Description: Implementation of ECE 306 Homework 09 scrolling menus:
//              - Splash screen using 3-line big middle display (" Anthony  ",
//                "Homework 9", " Bianchi  ") until a button is pressed
//              - Main Menu selecting between Resistors, Shapes, and Song
//              - Resistor_Menu(): Table 1 resistor color codes & values (0..9)
//              - Shapes_Menu(): Table 2 geometric shapes on 3-line big middle
//                display with previous shape on Line 1, current on Line 2,
//                next on Line 3, and blank padding lines at both ends
//              - Song_Menu(): Table 3 Red and White song scrolling from right
//                to left on the big middle line exclusively on counter-clockwise
//                thumbwheel rotation across multiple comfortable twists, with
//                alternating Red & White / White & Red top/bottom headers
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+ / TI CGT MSP430 v21.6+
//==============================================================================

#include "msp430.h"
#include <string.h>
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/LCD.h"
#include "Include/sensor.h"
#include "Include/menus.h"

//------------------------------------------------------------------------------
// Global Homework 09 State Variables
//------------------------------------------------------------------------------
unsigned char hw9_menu_state    = HW9_STATE_SPLASH;
unsigned char hw9_selected_item = HW9_ITEM_RESISTORS;
unsigned int  hw9_song_offset   = RESET_STATE;
unsigned char lcd_is_big_mid    = FALSE;

static unsigned int song_last_adc    = RESET_STATE;
static unsigned char song_initialized = FALSE;

extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern volatile unsigned char display_changed;

//------------------------------------------------------------------------------
// Table 1: Green Menu - Resistor Color & Value Lookup Tables (FRAM const)
//------------------------------------------------------------------------------
static const char resistor_colors[HW9_MENU_10_COUNT][MAX_CHARS] = {
    "  Black   ",
    "  Brown   ",
    "   Red    ",
    "  Orange  ",
    "  Yellow  ",
    "  Green   ",
    "   Blue   ",
    "  Violet  ",
    "   Gray   ",
    "  White   "
};

static const char resistor_values[HW9_MENU_10_COUNT][MAX_CHARS] = {
    "    0     ",
    "    1     ",
    "    2     ",
    "    3     ",
    "    4     ",
    "    5     ",
    "    6     ",
    "    7     ",
    "    8     ",
    "    9     "
};

//------------------------------------------------------------------------------
// Table 2: Yellow Menu - Shapes Lookup Table (FRAM const)
//------------------------------------------------------------------------------
static const char shape_names[HW9_MENU_10_COUNT][MAX_CHARS] = {
    "  Circle  ",
    "  Square  ",
    " Triangle ",
    " Octagon  ",
    " Pentagon ",
    " Hexagon  ",
    "   Cube   ",
    "   Oval   ",
    "  Sphere  ",
    " Cylinder "
};

//------------------------------------------------------------------------------
// Table 3: Red Menu - Red and White Song Lyrics (FRAM const)
// Leading and trailing spaces allow words to scroll on from the right and
// scroll off the left cleanly on the 10-character big middle display line.
//------------------------------------------------------------------------------
static const char red_and_white_song[] =
    "          We're the Red and White from State "
    "And we know we are the best. "
    "A hand behind our back, "
    "We can take on all the rest. "
    "Come over the hill, Carolina. "
    "Devils and Deacs stand in line. "
    "The Red and White from N.C. State. "
    "Go State!          ";

#define HW9_SONG_TOTAL_LEN      (sizeof(red_and_white_song) - 1U)
#define HW9_SONG_MAX_OFFSET     (HW9_SONG_TOTAL_LEN - HW9_SONG_WINDOW_LEN)

//------------------------------------------------------------------------------
// Function: Ensure_LCD_4Line
// Description: Restores the DOGS104 display to standard 4-line mode if it is
//              currently in 3-line big-middle mode.
// Author: Anthony Bianchi
// Date: November 2026
// Inputs: None
// Outputs: None
// Globals Modified: lcd_is_big_mid
//------------------------------------------------------------------------------
void Ensure_LCD_4Line(void)
{
    if (lcd_is_big_mid)
    {
        lcd_4line();
        lcd_is_big_mid = FALSE;
    }
}

//------------------------------------------------------------------------------
// Function: Ensure_LCD_Big_Mid
// Description: Switches the DOGS104 display to 3-line big-middle mode if it is
//              currently in standard 4-line mode.
// Author: Anthony Bianchi
// Date: November 2026
// Inputs: None
// Outputs: None
// Globals Modified: lcd_is_big_mid
//------------------------------------------------------------------------------
void Ensure_LCD_Big_Mid(void)
{
    if (!lcd_is_big_mid)
    {
        lcd_BIG_mid();
        lcd_is_big_mid = TRUE;
    }
}

//------------------------------------------------------------------------------
// Function: Decode_Ten_Item_Index
// Description: Maps the 10-bit thumbwheel ADC value (0..1023) evenly into one
//              of 10 menu indices (0..9) without runtime division.
// Author: Anthony Bianchi
// Date: November 2026
// Inputs: adc_val - 10-bit thumbwheel ADC reading (0..1023)
// Outputs: unsigned char - Menu item index (0..9)
// Globals Modified: None
//------------------------------------------------------------------------------
static unsigned char Decode_Ten_Item_Index(unsigned int adc_val)
{
    unsigned char idx = RESET_STATE;
    unsigned int threshold = HW9_ADC_10_STEP;

    while ((idx < HW9_MENU_10_MAX_IDX) && (adc_val > threshold))
    {
        idx++;
        threshold += HW9_ADC_10_STEP;
    }
    return idx;
}

//------------------------------------------------------------------------------
// Function: Init_Menus
// Description: Resets the Homework 9 menu state machine to the initial splash
//              screen (" Anthony  " / "Homework 9" / " Bianchi  ").
// Author: Anthony Bianchi
// Date: November 2026
// Inputs: None
// Outputs: None
// Globals Modified: hw9_menu_state, hw9_selected_item, hw9_song_offset,
//                   song_initialized, song_last_adc
//------------------------------------------------------------------------------
void Init_Menus(void)
{
    hw9_menu_state    = HW9_STATE_SPLASH;
    hw9_selected_item = HW9_ITEM_RESISTORS;
    hw9_song_offset   = RESET_STATE;
    song_initialized  = FALSE;
    song_last_adc     = ADC_Thumb;
}

//------------------------------------------------------------------------------
// Function: Menus_Is_Locked
// Description: Indicates whether the user has entered the Homework 9 menu tree
//              past the splash screen so the thumbwheel scrolls menu items
//              instead of changing top-level diagnostic modes.
// Author: Anthony Bianchi
// Date: November 2026
// Inputs: None
// Outputs: unsigned char - TRUE if inside HW9 menus, FALSE if on splash screen
// Globals Modified: None
//------------------------------------------------------------------------------
unsigned char Menus_Is_Locked(void)
{
    return (hw9_menu_state != HW9_STATE_SPLASH) ? TRUE : FALSE;
}

//------------------------------------------------------------------------------
// Function: Main_Menu
// Description: Displays the 3-item Homework 9 Main Menu (Resistors, Shapes,
//              Song) controlled by the thumbwheel potentiometer.
// Author: Anthony Bianchi
// Date: November 2026
// Inputs: None
// Outputs: None
// Globals Modified: hw9_selected_item, display_line, display_changed
//------------------------------------------------------------------------------
void Main_Menu(void)
{
    unsigned int adc = ADC_Thumb;

    Ensure_LCD_4Line();

    if (adc <= HW9_ADC_MAIN_ITEM_0_MAX)
    {
        hw9_selected_item = HW9_ITEM_RESISTORS;
        strcpy(display_line[LINE_1], "MAIN MENU ");
        strcpy(display_line[LINE_2], ">Resistors");
        strcpy(display_line[LINE_3], " Shapes   ");
        strcpy(display_line[LINE_4], " Song     ");
    }
    else if (adc <= HW9_ADC_MAIN_ITEM_1_MAX)
    {
        hw9_selected_item = HW9_ITEM_SHAPES;
        strcpy(display_line[LINE_1], "MAIN MENU ");
        strcpy(display_line[LINE_2], " Resistors");
        strcpy(display_line[LINE_3], ">Shapes   ");
        strcpy(display_line[LINE_4], " Song     ");
    }
    else
    {
        hw9_selected_item = HW9_ITEM_SONG;
        strcpy(display_line[LINE_1], "MAIN MENU ");
        strcpy(display_line[LINE_2], " Resistors");
        strcpy(display_line[LINE_3], " Shapes   ");
        strcpy(display_line[LINE_4], ">Song     ");
    }

    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Resistor_Menu
// Description: Displays the Resistor Color Codes menu (Table 1). Line 1 and
//              Line 3 show headers "  Color   " and "  Value   "; Line 2 and
//              Line 4 show the selected resistor color and digit value (0..9).
// Author: Anthony Bianchi
// Date: November 2026
// Inputs: None
// Outputs: None
// Globals Modified: display_line, display_changed
//------------------------------------------------------------------------------
void Resistor_Menu(void)
{
    unsigned char idx = Decode_Ten_Item_Index(ADC_Thumb);

    Ensure_LCD_4Line();

    strcpy(display_line[LINE_1], "  Color   ");
    strcpy(display_line[LINE_2], resistor_colors[idx]);
    strcpy(display_line[LINE_3], "  Value   ");
    strcpy(display_line[LINE_4], resistor_values[idx]);

    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Shapes_Menu
// Description: Displays the 10 geometric shapes (Table 2) using the 3-line
//              lcd_BIG_mid() display mode. Line 2 (large middle line) shows the
//              current shape, Line 1 shows the previous shape (or blank at the
//              start), and Line 3 shows the next shape (or blank at the end).
// Author: Anthony Bianchi
// Date: November 2026
// Inputs: None
// Outputs: None
// Globals Modified: display_line, display_changed, lcd_is_big_mid
//------------------------------------------------------------------------------
void Shapes_Menu(void)
{
    unsigned char idx = Decode_Ten_Item_Index(ADC_Thumb);

    Ensure_LCD_Big_Mid();

    if (idx == RESET_STATE)
    {
        strcpy(display_line[LINE_1], "          ");
    }
    else
    {
        strcpy(display_line[LINE_1], shape_names[idx - ONE_TIME_VAL]);
    }

    strcpy(display_line[LINE_2], shape_names[idx]);

    if (idx >= HW9_MENU_10_MAX_IDX)
    {
        strcpy(display_line[LINE_3], "          ");
    }
    else
    {
        strcpy(display_line[LINE_3], shape_names[idx + ONE_TIME_VAL]);
    }

    strcpy(display_line[LINE_4], "          ");
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Song_Menu
// Description: Scrolls through the Red and White song lyrics (Table 3)
//              character-by-character from right to left on the big middle
//              line (Line 2) as the thumbwheel is rotated counter-clockwise.
//              Rotating clockwise has no effect, allowing multiple twists of
//              the thumbwheel to advance comfortably through the entire song.
//              Line 1 and Line 3 alternate between "Red&White " and "White&Red "
//              with each character advance.
// Author: Anthony Bianchi
// Date: November 2026
// Inputs: None
// Outputs: None
// Globals Modified: hw9_song_offset, song_last_adc, song_initialized,
//                   display_line, display_changed, lcd_is_big_mid
//------------------------------------------------------------------------------
void Song_Menu(void)
{
    unsigned int cur_adc = ADC_Thumb;
    unsigned int i;

    Ensure_LCD_Big_Mid();

    if (!song_initialized)
    {
        song_last_adc    = cur_adc;
        song_initialized = TRUE;
    }
    else
    {
        // Counter-clockwise rotation changes ADC in one direction; clockwise is ignored.
        // To ensure comfortable multi-twist scrolling regardless of pot polarity,
        // we advance whenever the user turns counter-clockwise (decreasing ADC by >= step)
        // and silently track reset turns in the opposite direction without rewinding.
        if (cur_adc > song_last_adc)
        {
            unsigned int delta_up = cur_adc - song_last_adc;
            if (delta_up >= (unsigned int)( ONE_TIME_VAL << HW9_SONG_BUCKET_SHIFT ))
            {
                unsigned int steps = delta_up >> HW9_SONG_BUCKET_SHIFT;
                song_last_adc += (steps << HW9_SONG_BUCKET_SHIFT);
                hw9_song_offset += steps;
                if (hw9_song_offset > HW9_SONG_MAX_OFFSET)
                {
                    hw9_song_offset = RESET_STATE;
                }
            }
        }
        else if ((song_last_adc - cur_adc) >= HW9_SONG_HYSTERESIS_ADC)
        {
            // Clockwise rewind of the thumbwheel: update baseline without changing song position
            song_last_adc = cur_adc;
        }
    }

    // Alternate Line 1 and Line 3 headers as song characters advance
    if ((hw9_song_offset & HW9_SONG_ALT_MASK) == RESET_STATE)
    {
        strcpy(display_line[LINE_1], "Red&White ");
        strcpy(display_line[LINE_3], "White&Red ");
    }
    else
    {
        strcpy(display_line[LINE_1], "White&Red ");
        strcpy(display_line[LINE_3], "Red&White ");
    }

    // Copy 10-character sliding window into the big middle line (Line 2)
    for (i = RESET_STATE; i < HW9_SONG_WINDOW_LEN; i++)
    {
        display_line[LINE_2][i] = red_and_white_song[hw9_song_offset + i];
    }
    display_line[LINE_2][LAST_CHAR_INDEX] = NULL_CHAR;
    strcpy(display_line[LINE_4], "          ");

    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Menus_Process
// Description: Periodic foreground dispatcher for Homework 09. Renders the
//              3-line big-middle splash screen until a button is pressed, or
//              dispatches the active menu function.
// Author: Anthony Bianchi
// Date: November 2026
// Inputs: None
// Outputs: None
// Globals Modified: display_line, display_changed, lcd_is_big_mid
//------------------------------------------------------------------------------
void Menus_Process(void)
{
    switch (hw9_menu_state)
    {
        case HW9_STATE_SPLASH:
            Ensure_LCD_Big_Mid();
            strcpy(display_line[LINE_1], " Anthony  ");
            strcpy(display_line[LINE_2], "Homework 9");
            strcpy(display_line[LINE_3], " Bianchi  ");
            strcpy(display_line[LINE_4], "          ");
            display_changed = TRUE;
            break;

        case HW9_STATE_MAIN_MENU:
            Main_Menu();
            break;

        case HW9_STATE_RESISTORS:
            Resistor_Menu();
            break;

        case HW9_STATE_SHAPES:
            Shapes_Menu();
            break;

        case HW9_STATE_SONG:
        default:
            Song_Menu();
            break;
    }
}

//------------------------------------------------------------------------------
// Function: Menus_Handle_SW1
// Description: Handles Switch 1 (SW1) actuation in Homework 9:
//              - From Splash screen: enters the Main Menu
//              - From Main Menu: enters the highlighted sub-menu (Resistors,
//                Shapes, or Song)
// Author: Anthony Bianchi
// Date: November 2026
// Inputs: None
// Outputs: None
// Globals Modified: hw9_menu_state, hw9_song_offset, song_initialized,
//                   display_changed
//------------------------------------------------------------------------------
void Menus_Handle_SW1(void)
{
    if (hw9_menu_state == HW9_STATE_SPLASH)
    {
        hw9_menu_state = HW9_STATE_MAIN_MENU;
        Ensure_LCD_4Line();
    }
    else if (hw9_menu_state == HW9_STATE_MAIN_MENU)
    {
        if (hw9_selected_item == HW9_ITEM_RESISTORS)
        {
            hw9_menu_state = HW9_STATE_RESISTORS;
        }
        else if (hw9_selected_item == HW9_ITEM_SHAPES)
        {
            hw9_menu_state = HW9_STATE_SHAPES;
        }
        else
        {
            hw9_menu_state   = HW9_STATE_SONG;
            hw9_song_offset  = RESET_STATE;
            song_initialized = FALSE;
        }
    }
    Menus_Process();
}

//------------------------------------------------------------------------------
// Function: Menus_Handle_SW2
// Description: Handles Switch 2 (SW2) actuation in Homework 9:
//              - From Splash screen: starts the Main Menu ("until a button is pressed")
//              - From any Sub-Menu (Resistors, Shapes, Song): returns to the
//                Main Menu and restores 4-line LCD format
//              - From Main Menu: steps back to the Splash screen so the user
//                can rotate the thumbwheel to another top-level mode if desired
// Author: Anthony Bianchi
// Date: November 2026
// Inputs: None
// Outputs: None
// Globals Modified: hw9_menu_state, display_changed
//------------------------------------------------------------------------------
void Menus_Handle_SW2(void)
{
    if (hw9_menu_state == HW9_STATE_SPLASH)
    {
        hw9_menu_state = HW9_STATE_MAIN_MENU;
        Ensure_LCD_4Line();
    }
    else if (hw9_menu_state == HW9_STATE_MAIN_MENU)
    {
        hw9_menu_state = HW9_STATE_SPLASH;
    }
    else
    {
        hw9_menu_state = HW9_STATE_MAIN_MENU;
        Ensure_LCD_4Line();
    }
    Menus_Process();
}
