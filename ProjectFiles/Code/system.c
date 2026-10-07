//==============================================================================
// File Name:    system.c
// Description:  Low-level microcontroller system utility routines and interrupt
//               management functions.
//
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#include "Include/functions.h"
#include "msp430.h"
#include "Include/macros.h"

//------------------------------------------------------------------------------
// Function: enable_interrupts
// Description: Sets the Global Interrupt Enable (GIE) bit in the Status Register
//              (SR) to permit peripheral and timer interrupt servicing.
//------------------------------------------------------------------------------
void enable_interrupts(void)
{
    __bis_SR_register(GIE);
}

//------------------------------------------------------------------------------
// Function: disable_interrupts
// Description: Clears the Global Interrupt Enable (GIE) bit in the Status Register
//              (SR) to atomically protect critical hardware sections.
//------------------------------------------------------------------------------
void disable_interrupts(void)
{
    __bic_SR_register(GIE);
}
