//==============================================================================
// File Name:    led.c
// Description:  Source file containing led configuration.
//
// Author:       Anthony Bianchi
// Date:         September 2026
// Built with:   Code Composer Studio v12+
// Globals:      None
//==============================================================================
#include "Include/LCD.h"
#include "Include/macros.h"
#include "msp430.h"
#include "Include/functions.h"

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
