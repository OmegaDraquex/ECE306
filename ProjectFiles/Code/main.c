//------------------------------------------------------------------------------
//
//  Description: This file contains the Main Routine - "While" Operating System
//
//  Jim Carlson
//  Jan 2023
//  Built with Code Composer Version: CCS12.4.0.00007_win64
//------------------------------------------------------------------------------

//------------------------------------------------------------------------------
#include "msp430.h"
#include <string.h>
#include "Include/functions.h"
#include "Include/LCD.h"
#include "Include/ports.h"
#include "Include/macros.h"

// Function Prototypes
void main(void);
void Init_Conditions(void);
void Carlson_StateMachine(void);

// Global Variables
volatile char slow_input_down;

extern volatile unsigned int Time_Sequence;
extern volatile char one_time;
unsigned int test_value;
char chosen_direction;
char change;

unsigned int wheel_move;
char forward;

// void main(void){
void main(void)
{
  //    WDTCTL = WDTPW | WDTHOLD;   // stop watchdog timer

  //------------------------------------------------------------------------------
  // Main Program
  // This is the main routine for the program. Execution of code starts here.
  // The operating system is Back Ground Fore Ground.
  //
  //------------------------------------------------------------------------------
  PM5CTL0 &= ~LOCKLPM5;
  // Disable the GPIO power-on default high-impedance mode to activate
  // previously configured port settings

  Init_Ports();      // Initialize Ports
  Init_Clocks();     // Initialize Clock System
  Init_Conditions(); // Initialize Variables and Initial Conditions
  Init_Timers();     // Initialize Timers
  Init_LCD();        // Initialize LCD
                     // P2OUT &= ~RESET_LCD;

  wheel_move = 0;
  forward = TRUE;

  //------------------------------------------------------------------------------
  // Begining of the "While" Operating System
  //------------------------------------------------------------------------------
  while (ALWAYS)
  {                         // Can the Operating system run
    Carlson_StateMachine(); // Run a Time Based State Machine
    Switches_Process();     // Check for switch state change
    Display_Process();      // Update Display
    P3OUT ^= TEST_PROBE;    // Change State of TEST_PROBE OFF
  }
  //------------------------------------------------------------------------------
}

void Init_LEDs(void)
{
  //------------------------------------------------------------------------------
  // LED Configurations
  //------------------------------------------------------------------------------
  // Turns on both LEDs
  P1OUT &= ~RED_LED;
  P6OUT &= ~GRN_LED;
  //------------------------------------------------------------------------------
}

void Carlson_StateMachine(void)
{
  switch (Time_Sequence)
  {
  case 250: //
    if (one_time)
    {
      Init_LEDs();
      lcd_BIG_mid();
      display_changed = 1;
      one_time = 0;
    }
    Time_Sequence = 0; //
    break;
  case 200: //
    if (one_time)
    {
      //          P1OUT &= ~RED_LED;            // Change State of LED 4
      P6OUT |= GRN_LED; // Change State of LED 5
      one_time = 0;
    }
    break;
  case 150: //
    if (one_time)
    {
      P1OUT |= RED_LED;  // Change State of LED 4
      P6OUT &= ~GRN_LED; // Change State of LED 5
      one_time = 0;
    }
    break;
  case 100: //
    if (one_time)
    {
      //          lcd_4line();
      lcd_BIG_bot();
      P6OUT |= GRN_LED; // Change State of LED 5
      display_changed = 1;
      one_time = 0;
    }
    break;
  case 50: //
    if (one_time)
    {
      one_time = 0;
    }
    break; //
  default:
    break;
  }
}
