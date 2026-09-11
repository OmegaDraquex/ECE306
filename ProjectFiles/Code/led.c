//==============================================================================
// File Name:    led.c
// Description:  Source file containing led configuration.
//
// Author:       Anthony Bianchi
// Date:         September 2026
// Built with:   Code Composer Studio v12+
// Globals:      None
//==============================================================================

//------------------------------------------------------------------------------
// Utilization
//------------------------------------------------------------------------------
// Init_LEDs - configures the LED pins to a known startup state.
//------------------------------------------------------------------------------

#include "Include/LCD.h"
#include "Include/macros.h"
#include "msp430.h"
#include "Include/functions.h"

//------------------------------------------------------------------------------
// Function: Init_LEDs
// Description: Configures the LED outputs to a known off state so the board
//              starts in a clean, deterministic condition before application
//              tasks begin toggling or driving indicators.
// Parameters: None
// Returns: None
//------------------------------------------------------------------------------
void Init_LEDs(void)
{
  //------------------------------------------------------------------------------
  // LED Configurations
  //------------------------------------------------------------------------------
  // Turns on both LEDs
  P1OUT &= ~RED_LED;
  P6OUT &= ~GRN_LED;
  //------------------------------------------------------------------------------
}
