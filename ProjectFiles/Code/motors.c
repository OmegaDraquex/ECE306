//==============================================================================
// File Name:    motors.c
// Description:  Motor PWM control via Timer B3, H-Bridge shoot-through safety
//               monitoring, and autonomous movement state machines for Project 5
//               and Project 6 line detection / circle navigation.
//
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#include "Include/macros.h"
#include "msp430.h"
#include "Include/functions.h"
#include "Include/ports.h"
#include "Include/sensor.h"
#include <string.h>

// External display and system tick tracking
extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern volatile unsigned char display_changed;
extern volatile unsigned int  time_ticks_5ms;
extern volatile char          event;

// Project 5 sequence control variables
unsigned int p5_state = P5_IDLE;
unsigned int p5_timer = STARTCOUNT;

// Project 6 sequence control variables (Allocates global memory for linker)
volatile unsigned char p6_state            = P6_IDLE;
volatile unsigned int  p6_timer            = STARTCOUNT;
unsigned char          line_first_detected = DETECTOR_NONE;

//------------------------------------------------------------------------------
// Function: Init_Motors_PWM
// Description: Configures Timer B3 CCR registers for high-speed PWM motor drive.
//              Pins P6.1, P6.2, P6.3, P6.4 configured for primary module function.
//------------------------------------------------------------------------------
void Init_Motors_PWM(void)
{
    // Configure Port 6 motor drive pins for Timer B3 module output
    P6SEL0 |=  (R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE);
    P6SEL1 &= ~(R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE);
    P6DIR  |=  (R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE);

    // Set PWM period (1000 counts at 8MHz SMCLK = 8 kHz PWM frequency)
    TB3CCR0 = PWM_PERIOD - 1;

    // Reset / Set output mode (OUTMOD_7) for glitch-free high-side PWM
    TB3CCTL1 = OUTMOD_7;
    TB3CCTL2 = OUTMOD_7; // LEFT_FORWARD  (TB3CCR2)
    TB3CCTL3 = OUTMOD_7; // LEFT_REVERSE  (TB3CCR3)
    TB3CCTL4 = OUTMOD_7; // RIGHT_FORWARD (TB3CCR4)
    TB3CCTL5 = OUTMOD_7; // RIGHT_REVERSE (TB3CCR5)

    // Ensure all drive signals start at 0% duty cycle
    All_Motors_Off();

    // Start Timer B3 in Up mode sourced from SMCLK
    TB3CTL = TBSSEL__SMCLK | MC__UP | TBCLR;
}

//------------------------------------------------------------------------------
// Function: All_Motors_Off
// Description: Immediately clears all PWM duty cycles to stop both motors.
//------------------------------------------------------------------------------
void All_Motors_Off(void)
{
    RIGHT_FORWARD_SPEED = WHEEL_OFF;
    RIGHT_REVERSE_SPEED = WHEEL_OFF;
    LEFT_FORWARD_SPEED  = WHEEL_OFF;
    LEFT_REVERSE_SPEED  = WHEEL_OFF;
}

//------------------------------------------------------------------------------
// Low-Level Motor Drive Primitives
//------------------------------------------------------------------------------
void Set_Right_Motor_Forward(unsigned int speed)
{
    RIGHT_REVERSE_SPEED = WHEEL_OFF;
    RIGHT_FORWARD_SPEED = speed;
}

void Set_Left_Motor_Forward(unsigned int speed)
{
    LEFT_REVERSE_SPEED  = WHEEL_OFF;
    LEFT_FORWARD_SPEED  = speed;
}

void Set_Right_Motor_Reverse(unsigned int speed)
{
    RIGHT_FORWARD_SPEED = WHEEL_OFF;
    RIGHT_REVERSE_SPEED = speed;
}

void Set_Left_Motor_Reverse(unsigned int speed)
{
    LEFT_FORWARD_SPEED  = WHEEL_OFF;
    LEFT_REVERSE_SPEED  = speed;
}

//------------------------------------------------------------------------------
// High-Level Motion Commands
//------------------------------------------------------------------------------
void Move_Forward(unsigned int left_speed, unsigned int right_speed)
{
    Set_Left_Motor_Forward(left_speed);
    Set_Right_Motor_Forward(right_speed);
}

void Move_Reverse(unsigned int left_speed, unsigned int right_speed)
{
    Set_Left_Motor_Reverse(left_speed);
    Set_Right_Motor_Reverse(right_speed);
}

void Spin_Clockwise(unsigned int left_speed, unsigned int right_speed)
{
    Set_Left_Motor_Forward(left_speed);
    Set_Right_Motor_Reverse(right_speed);
}

void Spin_Counterclockwise(unsigned int left_speed, unsigned int right_speed)
{
    Set_Left_Motor_Reverse(left_speed);
    Set_Right_Motor_Forward(right_speed);
}

void Pivot_Right(unsigned int outside_speed)
{
    LEFT_REVERSE_SPEED  = WHEEL_OFF;
    RIGHT_REVERSE_SPEED = WHEEL_OFF;
    RIGHT_FORWARD_SPEED = WHEEL_OFF;
    LEFT_FORWARD_SPEED  = outside_speed;
}

void Pivot_Left(unsigned int outside_speed)
{
    LEFT_REVERSE_SPEED  = WHEEL_OFF;
    RIGHT_REVERSE_SPEED = WHEEL_OFF;
    LEFT_FORWARD_SPEED  = WHEEL_OFF;
    RIGHT_FORWARD_SPEED = outside_speed;
}

//------------------------------------------------------------------------------
// Function: Check_Motor_Safety
// Description: Verifies that forward and reverse gates are never active
//              simultaneously, preventing H-Bridge shoot-through currents.
//------------------------------------------------------------------------------
void Check_Motor_Safety(void)
{
    if ((P6IN & L_FORWARD) && (P6IN & L_REVERSE))
    {
        All_Motors_Off();
        P1OUT |= RED_LED;
    }

    if ((P6IN & R_FORWARD) && (P6IN & R_REVERSE))
    {
        All_Motors_Off();
        P1OUT |= RED_LED;
    }
}

//==============================================================================
// PROJECT 6: Autonomous Circle Navigation & Line Detection State Machine
//==============================================================================

//------------------------------------------------------------------------------
// Function: Start_Project_6
// Description: Initializes Project 6 autonomous sequence with a 1-second delay
//              after Switch 1 is pressed.
//------------------------------------------------------------------------------
void Start_Project_6(void)
{
    All_Motors_Off();
    Emitter_On();                   // Turn on IR emitter to settle before reading
    p6_timer = STARTCOUNT;
    p6_state = P6_START_DELAY;
    event = PROJECT6_RUN;
    line_first_detected = DETECTOR_NONE;
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Run_Project_6
// Description: Manages the Project 6 sequence:
//              1. Delays 1 second after SW1 press.
//              2. Drives forward to find the 3-foot black line circle.
//              3. Stops when either detector senses the black line.
//              4. Holds stop for 3.5 seconds displaying "Black Line" "Detected".
//              5. Alternating-wheel stepper: rotates outer wheel until white,
//                 then inner wheel until black, repeating for N cycles.
//              6. Halts over the line and displays detected ADC values.
//------------------------------------------------------------------------------
void Run_Project_6(void)
{
    static unsigned int  last_ticks  = STARTCOUNT;
    unsigned int         current_ticks = time_ticks_5ms;
    unsigned int         elapsed_ticks = current_ticks - last_ticks;
    static unsigned char walk_cycle  = STARTCOUNT;

    // Run on 5 ms interrupt time base without dropping coalesced ticks
    if (elapsed_ticks == 0)
    {
        return;
    }
    last_ticks = current_ticks;
    p6_timer += elapsed_ticks;

    switch (p6_state)
    {
    case P6_IDLE:
        All_Motors_Off();
        break;

    //--------------------------------------------------------------------------
    // State 1: 1-Second Mandatory Start Delay
    //--------------------------------------------------------------------------
    case P6_START_DELAY:
        All_Motors_Off();
        if (p6_timer >= TIME_1_SEC)
        {
            p6_timer = STARTCOUNT;
            walk_cycle = STARTCOUNT;
            line_first_detected = DETECTOR_NONE;

            // Drive forward searching for the circle
            Move_Forward(P6_SEARCH_SPEED_LEFT, P6_SEARCH_SPEED_RIGHT);
            p6_state = P6_SEARCH_LINE;
        }
        break;

    //--------------------------------------------------------------------------
    // State 2: Drive Forward Searching for Circle
    //--------------------------------------------------------------------------
    case P6_SEARCH_LINE:
        Move_Forward(P6_SEARCH_SPEED_LEFT, P6_SEARCH_SPEED_RIGHT);

        // Track whichever detector crosses onto the tape first
        if ((ADC_Left_Det >= BLACK_LINE_THRESHOLD_L) && (line_first_detected == DETECTOR_NONE))
        {
            line_first_detected = DETECTOR_LEFT;
        }
        else if ((ADC_Right_Det >= BLACK_LINE_THRESHOLD_R) && (line_first_detected == DETECTOR_NONE))
        {
            line_first_detected = DETECTOR_RIGHT;
        }

        // Stop immediately when either sensor senses black line
        if ((ADC_Left_Det >= BLACK_LINE_THRESHOLD_L) || (ADC_Right_Det >= BLACK_LINE_THRESHOLD_R))
        {
            All_Motors_Off();

            if (line_first_detected == DETECTOR_NONE)
            {
                line_first_detected = (ADC_Left_Det >= ADC_Right_Det) ? DETECTOR_LEFT : DETECTOR_RIGHT;
            }

            p6_timer = STARTCOUNT;
            walk_cycle = STARTCOUNT;
            p6_state = P6_LINE_DETECTED_STOP;
        }
        break;

    //--------------------------------------------------------------------------
    // State 3: Stop for 3.5 Seconds (TA Rubric Verification)
    //--------------------------------------------------------------------------
    case P6_LINE_DETECTED_STOP:
        All_Motors_Off();
        if (p6_timer >= TIME_3_5_SEC)
        {
            p6_timer = STARTCOUNT;
            walk_cycle = STARTCOUNT;

            // Step 1: Start rotating outer wheel forward
            if (line_first_detected == DETECTOR_RIGHT)
            {
                // Aligning Right: Outer wheel is Left
                Set_Left_Motor_Forward(P6_STEP_SPEED);
                Set_Right_Motor_Forward(WHEEL_OFF);
            }
            else
            {
                // Aligning Left: Outer wheel is Right
                Set_Right_Motor_Forward(P6_STEP_SPEED);
                Set_Left_Motor_Forward(WHEEL_OFF);
            }

            p6_state = P6_STEP_OUTER_WHEEL;
        }
        break;

    //--------------------------------------------------------------------------
    // State 4: Rotate Outer Wheel Forward Until Outer Sensor Sees White
    //--------------------------------------------------------------------------
    case P6_STEP_OUTER_WHEEL:
        {
            unsigned char outer_sees_white;

            if (line_first_detected == DETECTOR_RIGHT)
            {
                // Outer sensor is Left
                outer_sees_white = (ADC_Left_Det < BLACK_LINE_THRESHOLD_L);
            }
            else
            {
                // Outer sensor is Right
                outer_sees_white = (ADC_Right_Det < BLACK_LINE_THRESHOLD_R);
            }

            // Stop outer wheel once it swings off tape onto white (with minimum step & timeout)
            if ((outer_sees_white && (p6_timer >= P6_STEP_MIN_TICKS)) || (p6_timer >= P6_STEP_TIMEOUT_TICKS))
            {
                All_Motors_Off();
                p6_timer = STARTCOUNT;

                // Step 2: Now rotate inner wheel forward toward the line
                if (line_first_detected == DETECTOR_RIGHT)
                {
                    // Inner wheel is Right
                    Set_Right_Motor_Forward(P6_STEP_SPEED);
                    Set_Left_Motor_Forward(WHEEL_OFF);
                }
                else
                {
                    // Inner wheel is Left
                    Set_Left_Motor_Forward(P6_STEP_SPEED);
                    Set_Right_Motor_Forward(WHEEL_OFF);
                }

                p6_state = P6_STEP_INNER_WHEEL;
            }
        }
        break;

    //--------------------------------------------------------------------------
    // State 5: Rotate Inner Wheel Forward Until Inner Sensor Catches Black Tape
    //--------------------------------------------------------------------------
    case P6_STEP_INNER_WHEEL:
        {
            unsigned char inner_sees_black;

            if (line_first_detected == DETECTOR_RIGHT)
            {
                // Inner sensor is Right
                inner_sees_black = (ADC_Right_Det >= BLACK_LINE_THRESHOLD_R);
            }
            else
            {
                // Inner sensor is Left
                inner_sees_black = (ADC_Left_Det >= BLACK_LINE_THRESHOLD_L);
            }

            // Stop inner wheel once black line is touched
            if ((inner_sees_black && (p6_timer >= P6_STEP_MIN_TICKS)) || (p6_timer >= P6_STEP_TIMEOUT_TICKS))
            {
                All_Motors_Off();
                p6_timer = STARTCOUNT;
                walk_cycle++;

                unsigned char both_black = (ADC_Left_Det >= BLACK_LINE_THRESHOLD_L) &&
                                           (ADC_Right_Det >= BLACK_LINE_THRESHOLD_R);

                // Stop if both sensors are over the black tape OR cycle limit reached
                if (both_black || (walk_cycle >= P6_MAX_WALK_CYCLES))
                {
                    p6_state = P6_LINE_ALIGNED;
                }
                else
                {
                    // Repeat next alternating step cycle
                    if (line_first_detected == DETECTOR_RIGHT)
                    {
                        Set_Left_Motor_Forward(P6_STEP_SPEED);
                        Set_Right_Motor_Forward(WHEEL_OFF);
                    }
                    else
                    {
                        Set_Right_Motor_Forward(P6_STEP_SPEED);
                        Set_Left_Motor_Forward(WHEEL_OFF);
                    }
                    p6_state = P6_STEP_OUTER_WHEEL;
                }
            }
        }
        break;

    //--------------------------------------------------------------------------
    // State 6: Aligned & Stopped Squarely Over Black Line Circle
    //--------------------------------------------------------------------------
    case P6_LINE_ALIGNED:
    default:
        All_Motors_Off();
        break;
    }
}

//==============================================================================
// PROJECT 5: Timed Movement Sequence (Preserved for Backwards Compatibility)
//==============================================================================

void Start_Project_5(void)
{
    All_Motors_Off();
    p5_timer = STARTCOUNT;
    p5_state = P5_START_DELAY;
    event = PROJECT5_RUN;
    strcpy(display_line[LINE_1], "START IN 3");
    strcpy(display_line[LINE_2], "PROJECT 05");
    display_changed = TRUE;
}

void Run_Project_5(void)
{
    static unsigned int last_ticks = STARTCOUNT;
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed_ticks = current_ticks - last_ticks;

    if (elapsed_ticks == 0)
    {
        return;
    }
    last_ticks = current_ticks;
    p5_timer += elapsed_ticks;

    switch (p5_state)
    {
    case P5_IDLE:
        All_Motors_Off();
        break;

    case P5_START_DELAY:
        All_Motors_Off();
        if (p5_timer < TIME_1_SEC) {
            strcpy(display_line[LINE_1], "START IN 3");
        } else if (p5_timer < TIME_2_SEC) {
            strcpy(display_line[LINE_1], "START IN 2");
        } else {
            strcpy(display_line[LINE_1], "START IN 1");
        }
        display_changed = TRUE;

        if (p5_timer >= TIME_3_SEC)
        {
            p5_timer = STARTCOUNT;
            Move_Forward(FWD_SPEED_LEFT, FWD_SPEED_RIGHT);
            p5_state = P5_FWD_1;
        }
        break;

    case P5_FWD_1:
        strcpy(display_line[LINE_1], "FORWARD 1s");
        display_changed = TRUE;
        if (p5_timer >= TIME_1_SEC)
        {
            p5_timer = STARTCOUNT;
            All_Motors_Off();
            p5_state = P5_PAUSE_1;
        }
        break;

    case P5_PAUSE_1:
        strcpy(display_line[LINE_1], " PAUSE 1s ");
        display_changed = TRUE;
        if (p5_timer >= TIME_1_SEC)
        {
            p5_timer = STARTCOUNT;
            Move_Reverse(REV_SPEED_LEFT, REV_SPEED_RIGHT);
            p5_state = P5_REV_2;
        }
        break;

    case P5_REV_2:
        strcpy(display_line[LINE_1], "REVERSE 2s");
        display_changed = TRUE;
        if (p5_timer >= TIME_2_SEC)
        {
            p5_timer = STARTCOUNT;
            All_Motors_Off();
            p5_state = P5_PAUSE_2;
        }
        break;

    case P5_PAUSE_2:
        strcpy(display_line[LINE_1], " PAUSE 1s ");
        display_changed = TRUE;
        if (p5_timer >= TIME_1_SEC)
        {
            p5_timer = STARTCOUNT;
            Move_Forward(FWD_SPEED_LEFT, FWD_SPEED_RIGHT);
            p5_state = P5_FWD_2;
        }
        break;

    case P5_FWD_2:
        strcpy(display_line[LINE_1], "FORWARD 1s");
        display_changed = TRUE;
        if (p5_timer >= TIME_1_SEC)
        {
            p5_timer = STARTCOUNT;
            All_Motors_Off();
            p5_state = P5_PAUSE_3;
        }
        break;

    case P5_PAUSE_3:
        strcpy(display_line[LINE_1], " PAUSE 1s ");
        display_changed = TRUE;
        if (p5_timer >= TIME_1_SEC)
        {
            p5_timer = STARTCOUNT;
            Spin_Clockwise(SPIN_SPEED_LEFT, SPIN_SPEED_RIGHT);
            p5_state = P5_SPIN_CW;
        }
        break;

    case P5_SPIN_CW:
        strcpy(display_line[LINE_1], "SPIN CW 3s");
        display_changed = TRUE;
        if (p5_timer >= TIME_3_SEC)
        {
            p5_timer = STARTCOUNT;
            All_Motors_Off();
            p5_state = P5_PAUSE_4;
        }
        break;

    case P5_PAUSE_4:
        strcpy(display_line[LINE_1], " PAUSE 2s ");
        display_changed = TRUE;
        if (p5_timer >= TIME_2_SEC)
        {
            p5_timer = STARTCOUNT;
            Spin_Counterclockwise(SPIN_SPEED_LEFT, SPIN_SPEED_RIGHT);
            p5_state = P5_SPIN_CCW;
        }
        break;

    case P5_SPIN_CCW:
        strcpy(display_line[LINE_1], "SPIN CCW3s");
        display_changed = TRUE;
        if (p5_timer >= TIME_3_SEC)
        {
            p5_timer = STARTCOUNT;
            All_Motors_Off();
            p5_state = P5_PAUSE_5;
        }
        break;

    case P5_PAUSE_5:
        strcpy(display_line[LINE_1], " PAUSE 2s ");
        display_changed = TRUE;
        if (p5_timer >= TIME_2_SEC)
        {
            p5_timer = STARTCOUNT;
            p5_state = P5_DONE;
        }
        break;

    case P5_DONE:
        strcpy(display_line[LINE_1], " FINISHED ");
        display_changed = TRUE;
        All_Motors_Off();
        break;

    default:
        All_Motors_Off();
        p5_state = P5_IDLE;
        break;
    }
}
