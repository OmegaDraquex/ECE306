#include "Include/LCD.h"
#include "Include/macros.h"
#include "msp430.h"

void Init_LEDs(void);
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
