//==============================================================================
// File Name:    main.c
// Description:  Main application source file containing core routines.
//
// Author:       Anthony Bianchi
// Date:         September 2026
// Built with:   Code Composer Studio v12+
// Globals:      None
//==============================================================================

//------------------------------------------------------------------------------
// Utilization
//------------------------------------------------------------------------------
// main                 - startup entry point; configures hardware, then runs the
//                       foreground loop and state machine.
// Carlson_StateMachine - advances the timed operating states for display/LED
//                       updates.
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
extern char display_line[4][11];
extern char *display[4];
unsigned char display_mode;
extern volatile unsigned char display_changed;
extern volatile unsigned char update_display;
extern volatile unsigned int update_display_count;
extern volatile unsigned int Time_Sequence;
extern volatile char one_time;
unsigned int test_value;
char chosen_direction;
char change;
unsigned int Last_Time_Sequence;

volatile char state;
volatile char event;
unsigned int cycle_time;
unsigned int time_change;
unsigned int delay_start = 0;
unsigned int segment_count = 0;
unsigned int right_motor_count = 0;
unsigned int left_motor_count = 0;
volatile char state = WAIT;
volatile char event = NONE;
//------------------------------------------------------------------------------
// Function: main
// Description: Starts the embedded application, initializes the hardware and
//              software state, and then runs the main foreground loop that
//              services the state machine, switch processing, and display refresh
//              tasks continuously.
// Parameters: None
// Returns: None
//------------------------------------------------------------------------------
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
  Init_Display();
  Init_SPI_B1();
  Init_LCD();        // Initialize LCD
  Display_Text();


  //------------------------------------------------------------------------------
  // Beginning of the "While" Operating System
  //------------------------------------------------------------------------------
  while (ALWAYS)
  {                         // Can the Operating system run
    P6OUT |= LCD_BACKLITE;
 //   Carlson_StateMachine(); // Run a Time Based State Machine
    Display_Process();      // Update Display
    P3OUT ^= TEST_PROBE;    // Change State of TEST_PROBE OFF
    pseudo_clock();          // Increment the pseudo clock for timing
    Switches_Process();     // Check for switch state change
    switch_state_machine();    // Run the switch state machine to control motors
    
  }
  //------------------------------------------------------------------------------
}

//------------------------------------------------------------------------------
// Function: Carlson_StateMachine
// Description: Advances the system through the defined time-sequenced states and
//              triggers the relevant output updates, LED changes, and display
//              actions whenever a new state becomes active.
// Parameters: None
// Returns: None
//------------------------------------------------------------------------------
void Carlson_StateMachine(void)
{
  switch (Time_Sequence)
  {
  case TIME_SEQ_STATE_1: //
    if (one_time)
    {
      Init_LEDs();
      lcd_BIG_mid();
      display_changed = TRUE;
      one_time = FALSE;
    }
    Time_Sequence = FALSE; //
    break;
  case TIME_SEQ_STATE_2: //
    if (one_time)
    {
      //          P1OUT &= ~RED_LED;            // Change State of LED 4
      P6OUT |= GRN_LED; // Change State of LED 5
      one_time = FALSE;
    }
    break;
  case TIME_SEQ_STATE_3: //
    if (one_time)
    {
      P1OUT |= RED_LED;  // Change State of LED 4
      P6OUT &= ~GRN_LED; // Change State of LED 5
      one_time = FALSE;
    }
    break;
  case TIME_SEQ_STATE_4: //
    if (one_time)
    {
      //          lcd_4line();
      lcd_BIG_bot();
      P6OUT |= GRN_LED; // Change State of LED 5
      display_changed = TRUE;
      one_time = FALSE;
    }
    break;
  case TIME_SEQ_STATE_5: //
    if (one_time)
    {
      one_time = FALSE;
    }
    break; //
  default:
    break;
  }
}
