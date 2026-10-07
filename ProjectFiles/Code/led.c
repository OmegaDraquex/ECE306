//==============================================================================
// File Name:    led.c
// Description:  Indicator LED control, IR emitter switching, and LCD backlight
//               hardware output routines.
//
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/LCD.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"

//------------------------------------------------------------------------------
// Function: Init_LEDs
// Description: Configures the user LEDs to a known off state at system startup.
//------------------------------------------------------------------------------
void Init_LEDs(void)
{
    P1OUT &= ~RED_LED;    // Turn off Red LED (P1.0)
    P6OUT &= ~GRN_LED;    // Turn off Green LED (P6.6)
}

//------------------------------------------------------------------------------
// Function: IR_LED_control
// Description: Controls power to the center IR LED emitter (P2.2).
//------------------------------------------------------------------------------
void IR_LED_control(char selection)
{
    if (selection == ON)
    {
        P2OUT |= IR_LED;
    }
    else
    {
        P2OUT &= ~IR_LED;
    }
}

//------------------------------------------------------------------------------
// Function: Backlite_control
// Description: Controls the LCD backlight pin (P6.0).
//------------------------------------------------------------------------------
void Backlite_control(char selection)
{
    if (selection == ON)
    {
        P6OUT |= LCD_BACKLITE;
    }
    else
    {
        P6OUT &= ~LCD_BACKLITE;
    }
}
