//==============================================================================
// File Name:    init.c
// Description:  Source file containing system, variable, and hardware initialization routines.
//
// Author:       Anthony Bianchi
// Date:         September 2026
// Built with:   Code Composer Studio v12+
// Globals:      None
//==============================================================================

#include "Include/functions.h"
#include "msp430.h"
#include "Include/macros.h"
#include "Include/ports.h"

unsigned int wheel_move;
char forward;

void Init_Conditions(void){
    wheel_move = NO_MOVE;
    forward = TRUE;
}
