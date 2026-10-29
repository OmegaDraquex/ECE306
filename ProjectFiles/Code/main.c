//==============================================================================
// File Name: main.c
// Description: Main application entry point for ECE 306 Project 8:
//              - BNO055 9-DOF IMU software bit-banged I2C initialization
//              - Thumbwheel multi-mode testing & calibration dispatcher
//              - Project 7 2-lap black line circle navigation fallback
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
#include "Include/bno055.h"
#include "Include/test_modes.h"
#include "Include/serial.h"

volatile char event = NONE;
volatile char state = WAIT;

extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern volatile unsigned char display_changed;

//------------------------------------------------------------------------------
// Function: main
// Description: Microcontroller entry point. Configures system clocks, ports,
//              timers, SAC3 DAC, ADC sequencer, switches, DOGS104 LCD, and
//              probes the BNO055 IMU before launching foreground execution.
//------------------------------------------------------------------------------
void main(void)
{
    // Halt Watchdog Timer immediately before any port or peripheral operations
    WDTCTL = WDTPW | WDTHOLD;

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

    // Probe and initialize Adafruit 9-DOF BNO055 IMU (graceful fallback if absent)
    Init_BNO055();

    // Probe and initialize VL53L0X ToF and PMW3901 Flow sensors (graceful fallback if absent)
    Init_VL53L0X();
    Init_Flow_Sensor();

    // Initialize eUSCI_A0 (J9 / AD2) and eUSCI_A1 (J14 / USB Backchannel) dual UARTs
    Init_Serial();

    // Keep IR Emitter OFF at startup to conserve battery and prevent USB
    // current overload during CCS flashing.
    Emitter_Off();

    // Load initial Project 8 splash text into LCD buffers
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

        // Process incoming and outgoing serial UART telemetry on J9 and J14
        Process_Serial_IO();

        // Dispatch interrupt-latched switch events
        switch_control();

        // Execute active test mode or Project 7 state machine
        switch_state_machine();

        // Push updated text to the physical LCD screen every 200ms
        Display_Process();
    }
}
