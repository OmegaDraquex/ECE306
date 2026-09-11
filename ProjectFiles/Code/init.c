//==============================================================================
// File Name:    init.c
// Description:  Source file containing system, variable, and hardware initialization routines.
//
// Author:       Anthony Bianchi
// Date:         September 2026
// Built with:   Code Composer Studio v12+
// Globals:      None
//==============================================================================

//------------------------------------------------------------------------------
// Utilization
//------------------------------------------------------------------------------
// Init_Conditions - sets the startup motion flags to a known safe default.
//------------------------------------------------------------------------------

#include "Include/functions.h"
#include "msp430.h"
#include "Include/macros.h"
#include "Include/ports.h"

unsigned int wheel_move;
char forward;

//------------------------------------------------------------------------------
// Function: Init_Conditions
// Description: Initializes the robot's startup motion state so all condition flags
//              begin in a known, neutral state before the operating system starts
//              running its control logic.
// Parameters: None
// Returns: None
//------------------------------------------------------------------------------
void Init_Conditions(void){
    wheel_move = NO_MOVE;
    forward = TRUE;
}
