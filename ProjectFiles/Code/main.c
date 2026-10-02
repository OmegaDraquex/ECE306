//==============================================================================
// File Name:    main.c
// Description:  Main application source file for Project 5.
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

// --- Global Variable Definitions ---
volatile char event = NONE;   // <--- Added to resolve linker error
volatile char state = WAIT;   // <--- Added

extern char display_line[4][11];
extern char *display[4];
extern volatile unsigned char display_changed;
extern volatile unsigned char update_display;

void main(void)
{
    PM5CTL0 &= ~LOCKLPM5; // Unlock GPIO pins

    Init_Ports();         // Initialize I/O Ports
    Init_Clocks();        // Initialize Clock System (MCLK=8MHz, SMCLK=8MHz)
    Init_Timers();        // Configure Timer B0 (5ms tick)
    Init_Display();       // Clear LCD buffers
    Init_SPI_B1();        // Initialize SPI for LCD
    Init_LCD();           // Initialize LCD Controller
    All_Motors_Off();     // Ensure motors are completely off
    Init_Motors_PWM();    // Configure Timer B3 for motor PWM

    // Display initial splash
    Display_Text();
    strcpy(display_line[0], "PRESS SW1 ");
    strcpy(display_line[1], "PROJECT 05");
    display_changed = TRUE;

    // Enable global interrupts
    __bis_SR_register(GIE);

    //--------------------------------------------------------------------------
    // Operating System Foreground Loop
    //--------------------------------------------------------------------------
    while (ALWAYS)
    {
        P6OUT |= LCD_BACKLITE;       // Maintain LCD backlight
        P3OUT ^= TEST_PROBE;         // Test probe toggle

        Check_Motor_Safety();        // Hardware shoot-through protection (Step 12)
        Display_Process();           // Update LCD screen every 200ms
        Switches_Process();          // Poll SW1 & SW2 using 5ms ticks
        switch_state_machine();      // Run active motion sequence
    }
}

