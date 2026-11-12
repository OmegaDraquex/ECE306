//==============================================================================
// File Name: menus.c
// Description: HW9 Legacy Menus Deprecated Stub & Display Layout Helpers.
//              All large tables (lyrics, resistors, shapes) removed to free FRAM.
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+ / TI CGT MSP430 v21.6+
//==============================================================================

#include "msp430.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/LCD.h"
#include "Include/menus.h"

unsigned char hw9_menu_state    = HW9_STATE_SPLASH;
unsigned char hw9_selected_item = HW9_ITEM_RESISTORS;
unsigned int  hw9_song_offset   = RESET_STATE;
unsigned char lcd_is_big_mid    = FALSE;

void Ensure_LCD_4Line(void)
{
    if (lcd_is_big_mid)
    {
        lcd_4line();
        lcd_is_big_mid = FALSE;
        Display_Trigger_Backlight();
    }
}

void Ensure_LCD_Big_Mid(void)
{
    if (!lcd_is_big_mid)
    {
        lcd_BIG_mid();
        lcd_is_big_mid = TRUE;
        Display_Trigger_Backlight();
    }
}

void Init_Menus(void)
{
    hw9_menu_state    = HW9_STATE_SPLASH;
    hw9_selected_item = HW9_ITEM_RESISTORS;
    hw9_song_offset   = RESET_STATE;
}

void Main_Menu(void) {}
void Resistor_Menu(void) {}
void Shapes_Menu(void) {}
void Song_Menu(void) {}
void Menus_Process(void) {}
void Menus_Handle_SW1(void) {}
void Menus_Handle_SW2(void) {}
unsigned char Menus_Is_Locked(void) { return FALSE; }
