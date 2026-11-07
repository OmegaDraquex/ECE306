//==============================================================================
// File Name: interupt_ports.c
// Description: Port Interrupt Service Routines for pushbutton actuation:
//              - Port 4 ISR (switchP4_interrupt): Switch 1 (P4.1) press
//              - Port 2 ISR (switchP2_interrupt): Switch 2 (P2.3) press
//              Implements Homework 6 hardware interrupt debouncing via
//              TB0CCR1 (SW1) and TB0CCR2 (SW2) and latches switch events
//              for cooperative foreground processing in switch.c.
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include <string.h>
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"

// Switch press event flags consumed by switch_control() in switch.c
volatile unsigned char sw1_pressed_flag = FALSE;
volatile unsigned char sw2_pressed_flag = FALSE;

extern volatile unsigned int backlight_count;
extern volatile unsigned int sw1_debounce_count;
extern volatile unsigned int sw2_debounce_count;
extern volatile unsigned char sw1_debounce_active;
extern volatile unsigned char sw2_debounce_active;

//------------------------------------------------------------------------------
// Function: switchP4_interrupt
// Description: Interrupt Service Routine for Port 4. Detects Switch 1 (P4.1)
//              falling-edge actuation, clears the interrupt flag, disables SW1
//              interrupt during debounce, turns off LCD backlight briefly to
//              acknowledge press, latches sw1_pressed_flag for Project 7 start,
//              and starts the independent TB0CCR1 debounce timer.
// Interrupt Source: Port 4 Pin 1 (SW1) Edge Interrupt (PORT4_VECTOR)
// Trigger Condition: High-to-low transition (1 -> 0) on P4.1 pushbutton press
// Globals Used/Mod: P4IFG (mod), P4IE (mod), P6OUT (mod), backlight_count (mod),
//                   sw1_debounce_active (mod), sw1_debounce_count (mod),
//                   sw1_pressed_flag (mod), TB0CCR1 (mod), TB0CCTL1 (mod),
//                   TB0R (read)
// Local Variables: None
//------------------------------------------------------------------------------
#pragma vector = PORT4_VECTOR
__interrupt void switchP4_interrupt(void)
{
    switch (__even_in_range(P4IV, P4IV_16))
    {
        case P4IV__P4IFG1: // SW1 on P4.1 (reading P4IV clears P4IFG1 automatically)
            // 1. Disable Switch 1 interrupt to block contact bounce
            P4IE &= ~SW1;

            // 2. Mark SW1 debounce active and zero the debounce counter
            sw1_debounce_active = TRUE;
            sw1_debounce_count = RESET_STATE;

            // 3. Turn off LCD backlight during debounce (restored in Timer0_B1_ISR)
            P6OUT &= ~LCD_BACKLITE;
            TB3CCR1 = LCD_BACKLITE_OFF;
            backlight_count = STARTCOUNT;

            // 4. Schedule and enable independent SW1 debounce timer on TB0CCR1
            TB0CCR1 = TB0R + TB0CCR1_INTERVAL;
            TB0CCTL1 &= ~CCIFG;
            TB0CCTL1 |= CCIE;

            // 5. Signal foreground switch handler that SW1 was pressed
            sw1_pressed_flag = TRUE;
            break;

        default:
            break;
    }
}

//------------------------------------------------------------------------------
// Function: switchP2_interrupt
// Description: Interrupt Service Routine for Port 2 using P2IV vector register.
//              Detects Switch 2 (P2.3) falling-edge actuation, clears interrupt
//              automatically via P2IV read, disables SW2 interrupt during debounce,
//              turns off LCD backlight briefly, latches sw2_pressed_flag,
//              and starts TB0CCR2 debounce timer.
// Interrupt Source: Port 2 Pin 3 (SW2) Edge Interrupt (PORT2_VECTOR)
// Trigger Condition: High-to-low transition (1 -> 0) on P2.3 pushbutton press
//------------------------------------------------------------------------------
#pragma vector = PORT2_VECTOR
__interrupt void switchP2_interrupt(void)
{
    switch (__even_in_range(P2IV, P2IV_16))
    {
        case P2IV__P2IFG3: // SW2 on P2.3 (reading P2IV clears P2IFG3 automatically)
            // 1. Disable Switch 2 interrupt to block contact bounce
            P2IE &= ~SW2;

            // 2. Mark SW2 debounce active and zero the debounce counter
            sw2_debounce_active = TRUE;
            sw2_debounce_count = RESET_STATE;

            // 3. Turn off LCD backlight during debounce (restored in Timer0_B1_ISR)
            P6OUT &= ~LCD_BACKLITE;
            TB3CCR1 = LCD_BACKLITE_OFF;
            backlight_count = STARTCOUNT;

            // 4. Schedule and enable independent SW2 debounce timer on TB0CCR2
            TB0CCR2 = TB0R + TB0CCR2_INTERVAL;
            TB0CCTL2 &= ~CCIFG;
            TB0CCTL2 |= CCIE;

            // 5. Signal foreground switch handler that SW2 was pressed
            sw2_pressed_flag = TRUE;
            break;

        default:
            break;
    }
}
