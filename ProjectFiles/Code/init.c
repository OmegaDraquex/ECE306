//==============================================================================
// File Name:    init.c
// Description:  
//
// Author:       Anthony Bianchi
// Date:         September 2026
// Built with:   Code Composer Studio v12+
// Globals:      None
//==============================================================================

#include "Include/functions.h"
#include "msp430.h"

void Init_Conditions(void)
{
  wheel_move = 0;
  forward = TRUE;
}
