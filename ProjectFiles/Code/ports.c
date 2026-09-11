//==============================================================================
// File Name:    ports.c
// Description:  Source file containing microcontroller input/output port configuration and management routines.
//
// Author:       Anthony Bianchi
// Date:         September 2026
// Built with:   Code Composer Studio v12+
// Globals:      None
//==============================================================================

#include "msp430.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/macros.h"

void Init_Ports(void)
{
  Init_Port_1();
  Init_Port_2();
  Init_Port_3();
  Init_Port_4();
  Init_Port_5();
  Init_Port_6();
}

void Init_Port_1(void)
{
  P1OUT  = P1OUT_INIT;
  P1DIR  = P1DIR_INIT;
  P1SEL0 = P1SEL0_INIT;
  P1SEL1 = P1SEL1_INIT;
  P1REN  = P1REN_INIT;
}

void Init_Port_2(void)
{
  P2OUT  = P2OUT_INIT;
  P2DIR  = P2DIR_INIT;
  P2SEL0 = P2SEL0_INIT;
  P2SEL1 = P2SEL1_INIT;
  P2REN  = P2REN_INIT;
}

void Init_Port_3(void)
{
  P3OUT  = P3OUT_INIT;
  P3DIR  = P3DIR_INIT;
  P3SEL0 = P3SEL0_INIT;
  P3SEL1 = P3SEL1_INIT;
  P3REN  = P3REN_INIT;
}

void Init_Port_4(void)
{
  P4OUT  = P4OUT_INIT;
  P4DIR  = P4DIR_INIT;
  P4SEL0 = P4SEL0_INIT;
  P4SEL1 = P4SEL1_INIT;
  P4REN  = P4REN_INIT;
}

void Init_Port_5(void)
{
  P5OUT  = P5OUT_INIT;
  P5DIR  = P5DIR_INIT;
  P5SEL0 = P5SEL0_INIT;
  P5SEL1 = P5SEL1_INIT;
  P5REN  = P5REN_INIT;
}

void Init_Port_6(void)
{
  P6OUT  = P6OUT_INIT;
  P6DIR  = P6DIR_INIT;
  P6SEL0 = P6SEL0_INIT;
  P6SEL1 = P6SEL1_INIT;
  P6REN  = P6REN_INIT;
}
