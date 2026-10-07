//==============================================================================
// File Name:    main.c
// Description:  Main application source file for Homework 06.
//               Initializes system clocks, I/O ports, interrupt-driven timers,
//               and DOGS104 LCD display. Runs the real-time cooperative foreground loop.
//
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

// System state tracking
volatile char event = NONE;
volatile char state = WAIT;

extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern volatile unsigned char display_changed;

//------------------------------------------------------------------------------
// Function:    main
// Description: Microcontroller entry point. Unlocks GPIO pins, initializes
//              clock system, hardware ports, timers, display subsystem, user
//              pushbutton interrupts, and enters the background operating loop.
// Inputs:      None
// Outputs:     None
// Globals:     PM5CTL0, P3OUT
//------------------------------------------------------------------------------
void main(void)
{
    // Unlock GPIO pins from high-impedance power-on state
    PM5CTL0 &= ~LOCKLPM5;

    // Peripheral and Hardware Initializations
    Init_Ports();             // Configure all GPIO and multiplexed pins
    Init_Clocks();            // Set MCLK = 8MHz, SMCLK = 8MHz, ACLK = 32.768kHz
    Init_Conditions();        // Clear global motion and tracking flags
    Init_Timers();            // Configure Timer B0 (50ms base tick, CCR0/CCR1/CCR2)
    Init_Display();           // Clear LCD display buffers and initialize line pointers
    Init_SPI_B1();            // Initialize SPI peripheral for LCD communication
    Init_LCD();               // Send initialization sequence to DOGS104 LCD
    Init_LEDs();              // Ensure user LEDs start in known off state
    Init_Switches();          // Configure switch interrupt state

    // Display initial Homework 06 splash screen
    Display_Text();

    // Enable global maskable interrupts (GIE bit in SR)
    enable_interrupts();

    //--------------------------------------------------------------------------
    // Operating System Foreground Loop
    //--------------------------------------------------------------------------
    while (ALWAYS)
    {
        // Toggle test probe on P3.0 to measure loop frequency on oscilloscope
        P3OUT ^= TEST_PROBE;

        // Refresh physical LCD screen at 200ms intervals or when changes are pending
        Display_Process();

        // Foreground switch hook
        switch_control();
    }
}
