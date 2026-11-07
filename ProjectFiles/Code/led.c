//==============================================================================
// File Name: led.c
// Description: Indicator LED control, IR emitter switching, and LCD backlight
//              hardware output routines.
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/LCD.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"

//------------------------------------------------------------------------------
// Function: Init_LEDs
// Description: Configures the LaunchPad user LEDs (Red on P1.0, Green on P6.6)
//              to a known off state at system startup.
// Inputs: None
// Outputs: None
// Globals: P1OUT, P6OUT
//------------------------------------------------------------------------------
void Init_LEDs(void)
{
    P1OUT &= ~RED_LED; // Turn off Red LED (P1.0)
    P6OUT &= ~GRN_LED; // Turn off Green LED (P6.6)
}

//------------------------------------------------------------------------------
// Function: IR_LED_control
// Description: Controls power to the center IR emitter LED (P2.2).
// Inputs: selection - ON (1) or OFF (0)
// Outputs: None
// Globals: P2OUT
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
// Description: Controls the DOGS104 LCD backlight output pin (P6.0).
// Inputs: selection - ON (1) or OFF (0)
// Outputs: None
// Globals: P6OUT
//------------------------------------------------------------------------------
void Backlite_control(char selection)
{
    if (selection == ON)
    {
        P6OUT |= LCD_BACKLITE;
        TB3CCR1 = LCD_BACKLITE_DIM;
    }
    else
    {
        P6OUT &= ~LCD_BACKLITE;
        TB3CCR1 = LCD_BACKLITE_OFF;
    }
}
