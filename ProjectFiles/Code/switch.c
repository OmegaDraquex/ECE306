//==============================================================================
// File Name:    switch.c
// Description:  Pushbutton interface routines, interrupt enable/disable helpers,
//               and switch control functions for Homework 06.
//
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"

//------------------------------------------------------------------------------
// Function:    Init_Switches
// Description: Initializes switch control subsystem, clears any pending
//              interrupt flags, and enables interrupts for SW1 and SW2.
// Inputs:      None
// Outputs:     None
// Globals:     P4IFG, P4IE, P2IFG, P2IE
//------------------------------------------------------------------------------
void Init_Switches(void)
{
    enable_switch_SW1();
    enable_switch_SW2();
}

//------------------------------------------------------------------------------
// Function:    enable_switch_SW1
// Description: Clears pending interrupt flag on Port 4 for SW1 and enables interrupt.
// Inputs:      None
// Outputs:     None
// Globals:     P4IFG, P4IE
//------------------------------------------------------------------------------
void enable_switch_SW1(void)
{
    P4IFG &= ~SW1;
    P4IE  |= SW1;
}

//------------------------------------------------------------------------------
// Function:    enable_switch_SW2
// Description: Clears pending interrupt flag on Port 2 for SW2 and enables interrupt.
// Inputs:      None
// Outputs:     None
// Globals:     P2IFG, P2IE
//------------------------------------------------------------------------------
void enable_switch_SW2(void)
{
    P2IFG &= ~SW2;
    P2IE  |= SW2;
}

//------------------------------------------------------------------------------
// Function:    disable_switch_SW1
// Description: Disables interrupt generation for Port 4 SW1.
// Inputs:      None
// Outputs:     None
// Globals:     P4IE
//------------------------------------------------------------------------------
void disable_switch_SW1(void)
{
    P4IE &= ~SW1;
}

//------------------------------------------------------------------------------
// Function:    disable_switch_SW2
// Description: Disables interrupt generation for Port 2 SW2.
// Inputs:      None
// Outputs:     None
// Globals:     P2IE
//------------------------------------------------------------------------------
void disable_switch_SW2(void)
{
    P2IE &= ~SW2;
}

//------------------------------------------------------------------------------
// Function:    switch_control
// Description: Cooperative foreground switch processing hook. All real-time
//              switch actuation and debounce timing are interrupt-driven.
// Inputs:      None
// Outputs:     None
// Globals:     None
//------------------------------------------------------------------------------
void switch_control(void)
{
    // Foreground switch processing if needed by higher level application
}

//------------------------------------------------------------------------------
// Function:    Switches_Process
// Description: Legacy polling compatibility stub. Replaced by interrupt subsystem.
// Inputs:      None
// Outputs:     None
// Globals:     None
//------------------------------------------------------------------------------
void Switches_Process(void)
{
    // Switches are fully interrupt-driven via Port 4 and Port 2 ISRs
}
