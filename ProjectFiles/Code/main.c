//==============================================================================
// File Name:    main.c
// Description:  Main application source file for Project 6 line detection
//               and circle navigation robot car.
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
#include "Include/sensor.h"

// System state and active event tracking
volatile char event = NONE;
volatile char state = WAIT;

extern char display_line[4][11];
extern volatile unsigned char display_changed;

//------------------------------------------------------------------------------
// Function: main
// Description: Microcontroller entry point. Initializes peripherals, unlocks
//              high-impedance GPIO mode, starts background hardware timers and
//              ADC, and enters the real-time cooperative foreground loop.
//------------------------------------------------------------------------------
void main(void)
{
    // Unlock GPIO pins from high-impedance power-on state
    PM5CTL0 &= ~LOCKLPM5;

    // Peripheral and Hardware Initializations
    Init_Ports();             // Configure all GPIO and multiplexed pins
    Init_Clocks();            // Set MCLK = 8MHz, SMCLK = 8MHz, ACLK = 32.768kHz
    Init_Conditions();        // Clear global motion and tracking flags
    Init_Timers();            // Configure Timer B0 (5ms periodic time base)
    Init_Display();           // Clear LCD display buffers and initialize line pointers
    Init_SPI_B1();            // Initialize SPI peripheral for LCD communication
    Init_LCD();               // Send initialization sequence to DOGS104 LCD
    All_Motors_Off();         // Ensure motor PWM outputs are off
    Init_Motors_PWM();        // Configure Timer B3 for 8kHz motor PWM
    Init_ADC();               // Configure 10-bit ADC for Thumbwheel and IR detectors

    // Start with IR Emitter OFF for baseline ambient calibration
    Emitter_Off();

    // Display initial Project 6 splash screen
    Display_Text();

    // Enable global maskable interrupts
    enable_interrupts();

    //--------------------------------------------------------------------------
    // Operating System Foreground Loop
    //--------------------------------------------------------------------------
    while (ALWAYS)
    {
        // Toggle test probe on P3.0 to measure loop frequency on oscilloscope
        P3OUT ^= TEST_PROBE;

        // Verify H-bridge shoot-through protection
        Check_Motor_Safety();

        // Format live sensor and line tracking values into display buffers
        Update_Sensor_Display();

        // Refresh physical LCD screen at 200ms intervals
        Display_Process();

        // Debounce SW1 (Project 6 Start) and SW2 (Emergency Stop / Emitter Toggle)
        Switches_Process();

        // Execute active autonomous movement state machine
        switch_state_machine();
    }
}
