//==============================================================================
// File Name:    motors.c
// Description:  Source file containing motor configuration.
//
// Author:       Anthony Bianchi
// Date:         September 2026
// Built with:   Code Composer Studio v12+
// Globals:      None
//==============================================================================

//------------------------------------------------------------------------------
// Utilization
//------------------------------------------------------------------------------
// functions/defs go here
//------------------------------------------------------------------------------

#include "Include/macros.h"
#include "msp430.h"
#include "Include/functions.h"
// Turns the motors off.
void All_Motors_Off(void){
    P6OUT &= ~(R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE);
}
// Turns the motors on in the forward direction.
void Forward(void){
    All_Motors_Off();
    P6OUT |= (R_FORWARD | L_FORWARD);
}
// Turns the motors on in the reverse direction.
void Reverse(void){
    All_Motors_Off();
    P6OUT |= (R_REVERSE | L_REVERSE);
}
// Turns the motors on to turn left.
void Left(void){
    All_Motors_Off();
    P6OUT |= (R_FORWARD | L_REVERSE);
}
// Turns the motors on to turn right.
void Right(void){
    All_Motors_Off();
    P6OUT |= (R_REVERSE | L_FORWARD);
}
