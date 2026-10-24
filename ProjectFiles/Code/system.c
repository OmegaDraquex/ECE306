//==============================================================================
// File Name: system.c
// Description: Low-level microcontroller system utility routines and global
//              interrupt enable/disable functions.
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "Include/functions.h"
#include "msp430.h"
#include "Include/macros.h"

//------------------------------------------------------------------------------
// Function: enable_interrupts
// Description: Sets the Global Interrupt Enable (GIE) bit in the Status
//              Register (SR) to permit peripheral, port, and timer interrupts.
// Inputs: None
// Outputs: None
// Globals: SR
//------------------------------------------------------------------------------
void enable_interrupts(void)
{
    __bis_SR_register(GIE);
}

//------------------------------------------------------------------------------
// Function: disable_interrupts
// Description: Clears the Global Interrupt Enable (GIE) bit in the Status
//              Register (SR) to protect critical hardware sections.
// Inputs: None
// Outputs: None
// Globals: SR
//------------------------------------------------------------------------------
void disable_interrupts(void)
{
    __bic_SR_register(GIE);
}
