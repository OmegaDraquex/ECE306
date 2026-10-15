//==============================================================================
// File Name:    interupt_ports.c
// Description:  Port interrupt service routines for pushbutton detection:
//               - Port 4: Switch 1 (P4.1) actuation detection
//               - Port 2: Switch 2 (P2.3) actuation detection
//               Performs instant switch acknowledgment, display Line 4 update,
//               backlight shutdown during debounce, and debounce timer scheduling.
//
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include <string.h>
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"

extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern volatile unsigned char display_changed;
extern volatile unsigned char update_display;

extern volatile unsigned int backlight_count;
extern volatile unsigned int sw1_debounce_count;
extern volatile unsigned int sw2_debounce_count;
extern volatile unsigned char sw1_debounce_active;
extern volatile unsigned char sw2_debounce_active;

//------------------------------------------------------------------------------
// Function:          switchP4_interrupt
// Description:       Interrupt Service Routine for Port 4. Detects Switch 1 (P4.1)
//                    press, disables SW1 interrupt, disables LCD backlight blinking,
//                    turns off backlight, updates LCD Line 4 to "Switch  1", and
//                    initiates independent debounce timer via TB0CCR1.
// Interrupt Source:  Port 4 Pin 1 (SW1) Interrupt
// Trigger Condition: High-to-low edge (falling edge 1 -> 0) on pushbutton press
// Globals Used/Mod:  P4IFG (mod), P4IE (mod), P6OUT (mod), TB0CCTL0 (mod),
//                    backlight_count (mod), sw1_debounce_active (mod),
//                    sw1_debounce_count (mod), TB0CCR1 (mod), TB0CCTL1 (mod),
//                    TB0R (read), display_line (mod), display_changed (mod),
//                    update_display (mod)
// Local Variables:   None
//------------------------------------------------------------------------------
#pragma vector = PORT4_VECTOR
__interrupt void switchP4_interrupt(void)
{
    if (P4IFG & SW1)
    {
        // 1. Clear pending Port 4 Switch 1 interrupt flag
        P4IFG &= ~SW1;

        // 2. Disable Switch 1 interrupt to prevent re-triggering during press
        P4IE &= ~SW1;

        // 3. Flag debounce in progress and reset debounce counter
        sw1_debounce_active = TRUE;
        sw1_debounce_count  = RESET_STATE;

        // 4. Turn off LCD Backlight and disable the backlight control timer
        P6OUT &= ~LCD_BACKLITE;
        TB0CCTL0 &= ~CCIE;
        backlight_count = STARTCOUNT;

        // 5. Schedule and enable the Switch 1 debounce timer (TB0CCR1)
        TB0CCR1 = TB0R + TB0CCR1_INTERVAL;
        TB0CCTL1 &= ~CCIFG;
        TB0CCTL1 |= CCIE;

        // 6. Update Line 4 display to indicate Switch 1 pressed ("Switch  1 ")
                display_line[LINE_4][0]  = 'S';
                display_line[LINE_4][1]  = 'w';
                display_line[LINE_4][2]  = 'i';
                display_line[LINE_4][3]  = 't';
                display_line[LINE_4][4]  = 'c';
                display_line[LINE_4][5]  = 'h';
                display_line[LINE_4][6]  = ' ';
                display_line[LINE_4][7]  = ' ';
                display_line[LINE_4][8]  = '1';
                display_line[LINE_4][9]  = ' ';
                display_line[LINE_4][10] = '\0';
                display_changed = TRUE;
                update_display  = TRUE;
    }
}

//------------------------------------------------------------------------------
// Function:          switchP2_interrupt
// Description:       Interrupt Service Routine for Port 2. Detects Switch 2 (P2.3)
//                    press, disables SW2 interrupt, disables LCD backlight blinking,
//                    turns off backlight, updates LCD Line 4 to "Switch  2", and
//                    initiates independent debounce timer via TB0CCR2.
// Interrupt Source:  Port 2 Pin 3 (SW2) Interrupt
// Trigger Condition: High-to-low edge (falling edge 1 -> 0) on pushbutton press
// Globals Used/Mod:  P2IFG (mod), P2IE (mod), P6OUT (mod), TB0CCTL0 (mod),
//                    backlight_count (mod), sw2_debounce_active (mod),
//                    sw2_debounce_count (mod), TB0CCR2 (mod), TB0CCTL2 (mod),
//                    TB0R (read), display_line (mod), display_changed (mod),
//                    update_display (mod)
// Local Variables:   None
//------------------------------------------------------------------------------
#pragma vector = PORT2_VECTOR
__interrupt void switchP2_interrupt(void)
{
    if (P2IFG & SW2)
    {
        // 1. Clear pending Port 2 Switch 2 interrupt flag
        P2IFG &= ~SW2;

        // 2. Disable Switch 2 interrupt to prevent re-triggering during press
        P2IE &= ~SW2;

        // 3. Flag debounce in progress and reset debounce counter
        sw2_debounce_active = TRUE;
        sw2_debounce_count  = RESET_STATE;

        // 4. Turn off LCD Backlight and disable the backlight control timer
        P6OUT &= ~LCD_BACKLITE;
        TB0CCTL0 &= ~CCIE;
        backlight_count = STARTCOUNT;

        // 5. Schedule and enable the Switch 2 debounce timer (TB0CCR2)
        TB0CCR2 = TB0R + TB0CCR2_INTERVAL;
        TB0CCTL2 &= ~CCIFG;
        TB0CCTL2 |= CCIE;

        // 6. Update Line 4 display to indicate Switch 2 pressed ("Switch  2 ")
        display_line[LINE_4][0]  = 'S';
        display_line[LINE_4][1]  = 'w';
        display_line[LINE_4][2]  = 'i';
        display_line[LINE_4][3]  = 't';
        display_line[LINE_4][4]  = 'c';
        display_line[LINE_4][5]  = 'h';
        display_line[LINE_4][6]  = ' ';
        display_line[LINE_4][7]  = ' ';
        display_line[LINE_4][8]  = '2';
        display_line[LINE_4][9]  = ' ';
        display_line[LINE_4][10] = '\0';
        display_changed = TRUE;
        update_display  = TRUE;
    }
}
