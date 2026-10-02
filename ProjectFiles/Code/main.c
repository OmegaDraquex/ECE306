//==============================================================================
// File Name:    main.c
// Description:  Main application source file containing startup, hardware
//               initialization, and the foreground polling loop for Project 5.
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include <string.h>
#include "Include/functions.h"
#include "Include/LCD.h"
#include "Include/ports.h"
#include "Include/macros.h"

// Global Variables
extern char display_line[4][11];
extern char *display[4];
extern volatile unsigned char display_changed;
extern volatile unsigned char update_display;

void main(void)
{
    PM5CTL0 &= ~LOCKLPM5; // Unlock GPIO pins

    Init_Ports();         // Initialize I/O Ports
    Init_Clocks();        // Initialize Clock System (MCLK=8MHz, SMCLK=8MHz)
    Init_Timers();        // Initialize Timer B0 (5ms interrupt)
    Init_Display();       // Clear LCD buffers & enable interrupts (GIE)
    Init_SPI_B1();        // Initialize SPI for LCD
    Init_LCD();           // Initialize LCD Controller
    Display_Text();       // Initial display splash
    All_Motors_Off();     // Ensure H-Bridge is completely de-energized
    Init_Motors_PWM();    // Configure Timer B3 for motor PWM

    // Enable Global Interrupts if not already enabled by Init_Display
    __bis_SR_register(GIE);

    //--------------------------------------------------------------------------
    // Operating System Foreground Loop
    //--------------------------------------------------------------------------
    while (ALWAYS)
    {
        P6OUT |= LCD_BACKLITE;       // Keep LCD backlight on
        P3OUT ^= TEST_PROBE;         // Toggle test probe pin for scope observation

        Check_Motor_Safety();        // Hardware safety monitor (Step 12)
        Run_Project_5();             // Project 5 timed movement state machine
        Display_Process();           // Update LCD screen when update_display flag is set
    }
}