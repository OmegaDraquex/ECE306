//==============================================================================
// File Name: main.c
// Description: Main application entry point for ECE 306 Project 7 (Black Line
//              Circle Navigation). Merges Homework 6 interrupt-driven switches
//              and timers with Project 6 line-intercept/alternating-wheel pivot
//              and Project 7 ambient/white/black calibration, 2-lap circle
//              following, center exit, and 0.2s display clock.
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include <string.h>
#include "Include/functions.h"
#include "Include/LCD.h"
#include "Include/ports.h"
#include "Include/macros.h"
#include "Include/sensor.h"

// System state and active project event tracking
volatile char event = NONE;
volatile char state = WAIT;

extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern volatile unsigned char display_changed;

//------------------------------------------------------------------------------
// Function: main
// Description: Microcontroller entry point. Unlocks high-impedance GPIO mode,
//              initializes clocks, ports, DAC motor power rail, Timer B0/B3,
//              LCD SPI display, 12-bit/10-bit ADC sequencer, and port switch
//              interrupts, then enters the real-time foreground loop.
// Inputs: None
// Outputs: None
// Globals: PM5CTL0, P3OUT
//------------------------------------------------------------------------------
void main(void)
{
    // Unlock GPIO pins from high-impedance power-on state
    PM5CTL0 &= ~LOCKLPM5;

    // Hardware & Peripheral Initializations
    Init_Ports();            // Configure GPIO pins and port interrupts
    Init_Clocks();           // Set MCLK = 8MHz, SMCLK = 8MHz, ACLK = 32.768kHz
    Init_Conditions();       // Reset global state machines and calibration vars
    Init_DAC();              // Configure SAC3 DAC buffer (~2.0V initial soft-start)
    Init_Timers();           // Configure Timer B0 (5ms tick, CCR1/CCR2 debounce)
    Init_Display();          // Clear LCD line buffers and assign line pointers
    Init_SPI_B1();           // Initialize SPI peripheral for DOGS104 LCD
    Init_LCD();              // Send startup sequence to DOGS104 LCD
    Init_LEDs();             // Ensure indicator LEDs start OFF
    Init_Switches();         // Enable Port 4 (SW1) and Port 2 (SW2) interrupts
    All_Motors_Off();        // Ensure all H-Bridge PWM outputs are 0% duty
    Init_Motors_PWM();       // Configure Timer B3 for 8 kHz motor PWM
    Init_ADC();              // Configure ADC for Thumbwheel, IR, and Battery

    // Keep IR Emitter OFF at startup to conserve battery and prevent USB
    // current overload during CCS flashing (enabled on calibration or run).
    Emitter_Off();

    // Load initial Project 7 splash text into LCD buffers
    Display_Text();

    // Enable global maskable interrupts (GIE)
    enable_interrupts();

    //--------------------------------------------------------------------------
    // Cooperative Foreground Loop
    //--------------------------------------------------------------------------
    while (ALWAYS)
    {
        // Toggle test probe on P3.0 for oscilloscope loop timing verification
        P3OUT ^= TEST_PROBE;

        // Monitor H-Bridge outputs to prevent shoot-through damage
        Check_Motor_Safety();

        // Dispatch interrupt-latched switch events (SW1 Start / SW2 Cal & Stop)
        switch_control();

        // Execute active autonomous movement state machine (Project 7 / 6 / 5)
        switch_state_machine();

        // Push updated text to the physical LCD screen every 200ms
        Display_Process();
    }
}
