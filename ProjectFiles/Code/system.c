//==============================================================================
// File Name:    system.c
// Description:  Central header file and system utilities containing core hardware configurations, interrupt control routines, and low-level system functions.
//
// Author:       Anthony Bianchi
// Date:         September 2026
// Built with:   Code Composer Studio v12+
// Globals:      None
//==============================================================================

//------------------------------------------------------------------------------
// Utilization
//------------------------------------------------------------------------------
// enable_interrupts - re-enables the global interrupt mask so timed and GPIO
//                     interrupts can run.
//------------------------------------------------------------------------------

//------------------------------------------------------------------------------
#include  "Include/functions.h"
#include  "msp430.h"
#include  "Include/macros.h"


//------------------------------------------------------------------------------
// System Configurations

// Tells the compiler to provide the value in reg as an input to an
// inline assembly block.  Even though the block contains no instructions,
// the compiler may not optimize it away, and is told that the value
// may change and should not be relied upon.

//inline void READ_AND_DISCARD(unsigned int reg) __attribute__((always_inline));
//void READ_AND_DISCARD(unsigned int reg){
//  asm volatile ("" : "=m" (reg) : "r" (reg));
//}

//------------------------------------------------------------------------------
// Function: enable_interrupts
// Description: Re-enables the global interrupt mask so the MSP430 can process
//              pending hardware and software interrupts while the application runs.
// Parameters: None
// Returns: None
//------------------------------------------------------------------------------
//inline void enable_interrupts(void) __attribute__((always_inline));
void enable_interrupts(void){
  __bis_SR_register(GIE);     // enable interrupts
//  asm volatile ("eint \n");
}

//inline void disable_interrupts(void) __attribute__((always_inline));
//void disable_interrupts(void){
//  asm volatile ("dint \n");
//}
