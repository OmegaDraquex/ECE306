//==============================================================================
// File Name:    ports.c
// Description:  Source file containing microcontroller input/output port configuration and management routines.
//
// Author:       Anthony Bianchi
// Date:         September 2026
// Built with:   Code Composer Studio v12+
// Globals:      None
//==============================================================================

//------------------------------------------------------------------------------
// Utilization
//------------------------------------------------------------------------------
// Init_Ports   - calls the per-port initialization sequence for the board.
// Init_PortN   - configures the matching GPIO/alternate-function registers.
//------------------------------------------------------------------------------

#include "msp430.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/macros.h"

//------------------------------------------------------------------------------
// Function: Init_Ports
// Description: Calls each port-specific initialization routine to configure the
//              microcontroller pins for the system's required input, output, and
//              peripheral functions before runtime operation begins.
// Parameters: None
// Returns: None
//------------------------------------------------------------------------------
void Init_Ports(void)
{
  Init_Port1();
  Init_Port2();
  Init_Port3(USE_GPIO);
  Init_Port4();
  Init_Port5();
  Init_Port6();
}

//------------------------------------------------------------------------------
// Function: Init_Port1
// Description: Configures the MSP430 Port 1 registers with the board's predefined
//              default output, direction, select, and pull-up/down settings.
// Parameters: None
// Returns: None
//------------------------------------------------------------------------------
void Init_Port1(void)
{
  P1OUT  = P1OUT_INIT;
  P1DIR  = P1DIR_INIT;
  P1SEL0 = P1SEL0_INIT;
  P1SEL1 = P1SEL1_INIT;
  P1REN  = P1REN_INIT;
}

//------------------------------------------------------------------------------
// Function: Init_Port2
// Description: Programs the Port 2 control registers to match the hardware's
//              designated pin configuration and electrical behavior.
// Parameters: None
// Returns: None
//------------------------------------------------------------------------------
void Init_Port2(void)
{
  P2OUT  = P2OUT_INIT;
  P2DIR  = P2DIR_INIT;
  P2SEL0 = P2SEL0_INIT;
  P2SEL1 = P2SEL1_INIT;
  P2REN  = P2REN_INIT;
}

//------------------------------------------------------------------------------
// Function: Init_Port3
// Description: Initializes the Port 3 register set so the peripheral pins are
//              configured consistently with the MSP430 design requirements.
// Parameters: None
// Returns: None
//------------------------------------------------------------------------------
void Init_Port3(char smclk_select)
{
  P3OUT  = P3OUT_INIT;
  P3DIR  = P3DIR_INIT;

  // HW 5: Configure P3.4 based on passed argument
  if (smclk_select == USE_SMCLK) {
      // Set P3.4 to output SMCLK 
      P3SEL0 |= SMCLK;
      P3SEL1 &= ~SMCLK;
  } 
  else if (smclk_select == USE_GPIO) {
      // Revert P3.4 to standard GPIO
      P3SEL0 &= ~SMCLK;
      P3SEL1 &= ~SMCLK;
  }
  else {
      // Fallback default to GPIO configuration
      P3SEL0 &= ~SMCLK;
      P3SEL1 &= ~SMCLK;
  }
  
  P3REN  = P3REN_INIT;
}


//------------------------------------------------------------------------------
// Function: Init_Port4
// Description: Applies the default configuration for Port 4 pins, ensuring the
//              GPIO settings are aligned with the board's connected interfaces.
// Parameters: None
// Returns: None
//------------------------------------------------------------------------------
void Init_Port4(void)
{
  P4OUT  = P4OUT_INIT; //
  P4DIR  = P4DIR_INIT;
  P4SEL0 = P4SEL0_INIT;
  P4SEL1 = P4SEL1_INIT;
  P4REN  = P4REN_INIT;
}

//------------------------------------------------------------------------------
// Function: Init_Port5
// Description: Configures Port 5's GPIO registers with the validated startup
//              settings required for the embedded hardware design.
// Parameters: None
// Returns: None
//------------------------------------------------------------------------------
void Init_Port5(void)
{
  P5OUT  = P5OUT_INIT;
  P5DIR  = P5DIR_INIT;
  P5SEL0 = P5SEL0_INIT;
  P5SEL1 = P5SEL1_INIT;
  P5REN  = P5REN_INIT;
}

//------------------------------------------------------------------------------
// Function: Init_Port6
// Description: Initializes the Port 6 pin configuration so the board-level
//              outputs and inputs are in their required default electrical state.
// Parameters: None
// Returns: None
//------------------------------------------------------------------------------
void Init_Port6(void)
{
  P6OUT  = P6OUT_INIT;
  P6DIR  |= P6DIR_INIT;
  P6SEL0 |= P6SEL0_INIT;
  P6SEL1 |= P6SEL1_INIT;
  P6REN  |= P6REN_INIT;
}
