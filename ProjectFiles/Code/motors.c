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

extern char display_line[4][11];
extern volatile unsigned char display_changed;
extern volatile unsigned int time_ticks_5ms;
extern volatile char event;

// Project 5 sequence control variables
unsigned int p5_state = P5_IDLE;
unsigned int p5_timer = 0;

// Project 6 sequence control variables
unsigned int p6_state            = P6_IDLE;
unsigned int p6_timer            = 0;
unsigned char line_first_detected = DETECTOR_NONE;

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
    RIGHT_FORWARD_SPEED = 0;
    RIGHT_REVERSE_SPEED = 0;
    LEFT_FORWARD_SPEED  = 0;
    LEFT_REVERSE_SPEED  = 0;
}

//------------------------------------------------------------------------------
// Low-Level Motor Drive Primitives
//------------------------------------------------------------------------------
void Set_Right_Motor_Forward(unsigned int speed)
{
    RIGHT_REVERSE_SPEED = 0;
    RIGHT_FORWARD_SPEED = speed;
}

void Set_Left_Motor_Forward(unsigned int speed)
{
    LEFT_REVERSE_SPEED = 0;
    LEFT_FORWARD_SPEED = speed;
}

void Set_Right_Motor_Reverse(unsigned int speed)
{
    RIGHT_FORWARD_SPEED = 0;
    RIGHT_REVERSE_SPEED = speed;
}

void Set_Left_Motor_Reverse(unsigned int speed)
{
    LEFT_FORWARD_SPEED = 0;
    LEFT_REVERSE_SPEED = speed;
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
    p6_timer = 0;
    p6_state = P6_START_DELAY;
    event = PROJECT6_RUN;
    line_first_detected = DETECTOR_NONE;

    strcpy(display_line[LINE_1], "STARTING..");
    strcpy(display_line[LINE_2], "DELAY 1s  ");
    strcpy(display_line[LINE_3], "PROJECT 06");
    strcpy(display_line[LINE_4], "  WAIT    ");
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Run_Project_6
// Description: Manages the Project 6 sequence:
//              1. Delays 1 second after SW1 press.
//              2. Drives forward to find the 3-foot black line circle.
//              3. Stops when either detector senses the black line.
//              4. Holds stop for 4 seconds displaying "Black Line" "Detected".
//              5. Turns and aligns detectors directly above the black line circle.
//              6. Halts over the line and displays detected ADC values.
//------------------------------------------------------------------------------
void Run_Project_6(void)
{
    static unsigned int last_ticks = 0;
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed_ticks = current_ticks - last_ticks;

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

    case P6_START_DELAY:
        // Wait 1.0 second (200 ticks * 5ms) before initiating movement
        All_Motors_Off();
        if (p6_timer >= TIME_1_SEC)
        {
            p6_timer = 0;
            Move_Forward(P6_SEARCH_SPEED_LEFT, P6_SEARCH_SPEED_RIGHT);
            p6_state = P6_SEARCH_LINE;

            strcpy(display_line[LINE_1], " SEARCHING");
            strcpy(display_line[LINE_2], " FOR LINE ");
            strcpy(display_line[LINE_3], "  MOVING  ");
            strcpy(display_line[LINE_4], "FORWARD...");
            display_changed = TRUE;
        }
        break;

    case P6_SEARCH_LINE:
        // Keep driving forward until a detector crosses onto black tape
        Move_Forward(P6_SEARCH_SPEED_LEFT, P6_SEARCH_SPEED_RIGHT);

        if ((ADC_Left_Det >= BLACK_LINE_THRESHOLD) || (ADC_Right_Det >= BLACK_LINE_THRESHOLD))
        {
            // Immediate stop upon line detection
            All_Motors_Off();

            // Track which detector struck the line first to choose turn direction
            if (ADC_Left_Det > ADC_Right_Det)
            {
                line_first_detected = DETECTOR_LEFT;
            }
            else
            {
                line_first_detected = DETECTOR_RIGHT;
            }

            p6_timer = 0;
            p6_state = P6_LINE_DETECTED_STOP;

            strcpy(display_line[LINE_1], "BLACK LINE");
            strcpy(display_line[LINE_2], " DETECTED ");
            strcpy(display_line[LINE_3], "  STOPPED ");
            strcpy(display_line[LINE_4], " WAIT 4s  ");
            display_changed = TRUE;
        }
        break;

    case P6_LINE_DETECTED_STOP:
        // Vehicle remains stopped for 4 seconds (within required 3 to 5 sec window)
        All_Motors_Off();
        strcpy(display_line[LINE_1], "BLACK LINE");
        strcpy(display_line[LINE_2], " DETECTED ");
        display_changed = TRUE;

        if (p6_timer >= TIME_4_SEC)
        {
            p6_timer = 0;
            p6_state = P6_ALIGN_LINE;

            // Turn towards the side of first detection to align over circle
            if (line_first_detected == DETECTOR_LEFT)
            {
                Spin_Counterclockwise(P6_ALIGN_SPIN_SPEED, P6_ALIGN_SPIN_SPEED);
            }
            else
            {
                Spin_Clockwise(P6_ALIGN_SPIN_SPEED, P6_ALIGN_SPIN_SPEED);
            }

            strcpy(display_line[LINE_1], " ALIGNING ");
            strcpy(display_line[LINE_2], " TO LINE  ");
            strcpy(display_line[LINE_3], " TURNING  ");
            strcpy(display_line[LINE_4], "..........");
            display_changed = TRUE;
        }
        break;

    case P6_ALIGN_LINE:
        // Continue turning until both sensors see black or calibration turn finishes
        if ((p6_timer >= P6_ALIGN_TURN_TIME) ||
            ((ADC_Left_Det >= BLACK_LINE_THRESHOLD) && (ADC_Right_Det >= BLACK_LINE_THRESHOLD)))
        {
            All_Motors_Off();
            p6_timer = 0;
            p6_state = P6_LINE_ALIGNED;

            strcpy(display_line[LINE_1], "BLACK LINE");
            strcpy(display_line[LINE_3], " ALIGNED  ");
            strcpy(display_line[LINE_4], " COMPLETE ");
            display_changed = TRUE;
        }
        break;

    case P6_LINE_ALIGNED:
        // Final state: car stationary with sensors straddling the circle
        All_Motors_Off();
        strcpy(display_line[LINE_1], "BLACK LINE");
        strcpy(display_line[LINE_3], " ALIGNED  ");
        strcpy(display_line[LINE_4], " COMPLETE ");
        display_changed = TRUE;
        break;

    default:
        All_Motors_Off();
        p6_state = P6_IDLE;
        break;
    }
}

//==============================================================================
// PROJECT 5: Timed Movement Sequence (Preserved & Optimized)
//==============================================================================

//------------------------------------------------------------------------------
// Function: Start_Project_5
// Description: Initiates Project 5 motion sequence.
//------------------------------------------------------------------------------
void Start_Project_5(void)
{
    All_Motors_Off();
    p5_timer = 0;
    p5_state = P5_START_DELAY;
    event = PROJECT5_RUN;
    strcpy(display_line[LINE_1], "START IN 3");
    strcpy(display_line[LINE_2], "PROJECT 05");
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: Run_Project_5
// Description: Optimized Project 5 sequence using accumulator tick tracking
//              to eliminate lost ticks and slow movement pacing.
//------------------------------------------------------------------------------
void Run_Project_5(void)
{
    static unsigned int last_ticks = 0;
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
            p5_timer = 0;
            Move_Forward(FWD_SPEED_LEFT, FWD_SPEED_RIGHT);
            p5_state = P5_FWD_1;
        }
        break;

    case P5_FWD_1:
        strcpy(display_line[LINE_1], "FORWARD 1s");
        display_changed = TRUE;
        if (p5_timer >= TIME_1_SEC)
        {
            p5_timer = 0;
            All_Motors_Off();
            p5_state = P5_PAUSE_1;
        }
        break;

    case P5_PAUSE_1:
        strcpy(display_line[LINE_1], " PAUSE 1s ");
        display_changed = TRUE;
        if (p5_timer >= TIME_1_SEC)
        {
            p5_timer = 0;
            Move_Reverse(REV_SPEED_LEFT, REV_SPEED_RIGHT);
            p5_state = P5_REV_2;
        }
        break;

    case P5_REV_2:
        strcpy(display_line[LINE_1], "REVERSE 2s");
        display_changed = TRUE;
        if (p5_timer >= TIME_2_SEC)
        {
            p5_timer = 0;
            All_Motors_Off();
            p5_state = P5_PAUSE_2;
        }
        break;

    case P5_PAUSE_2:
        strcpy(display_line[LINE_1], " PAUSE 1s ");
        display_changed = TRUE;
        if (p5_timer >= TIME_1_SEC)
        {
            p5_timer = 0;
            Move_Forward(FWD_SPEED_LEFT, FWD_SPEED_RIGHT);
            p5_state = P5_FWD_2;
        }
        break;

    case P5_FWD_2:
        strcpy(display_line[LINE_1], "FORWARD 1s");
        display_changed = TRUE;
        if (p5_timer >= TIME_1_SEC)
        {
            p5_timer = 0;
            All_Motors_Off();
            p5_state = P5_PAUSE_3;
        }
        break;

    case P5_PAUSE_3:
        strcpy(display_line[LINE_1], " PAUSE 1s ");
        display_changed = TRUE;
        if (p5_timer >= TIME_1_SEC)
        {
            p5_timer = 0;
            Spin_Clockwise(SPIN_SPEED_LEFT, SPIN_SPEED_RIGHT);
            p5_state = P5_SPIN_CW;
        }
        break;

    case P5_SPIN_CW:
        strcpy(display_line[LINE_1], "SPIN CW 3s");
        display_changed = TRUE;
        if (p5_timer >= TIME_3_SEC)
        {
            p5_timer = 0;
            All_Motors_Off();
            p5_state = P5_PAUSE_4;
        }
        break;

    case P5_PAUSE_4:
        strcpy(display_line[LINE_1], " PAUSE 2s ");
        display_changed = TRUE;
        if (p5_timer >= TIME_2_SEC)
        {
            p5_timer = 0;
            Spin_Counterclockwise(SPIN_SPEED_LEFT, SPIN_SPEED_RIGHT);
            p5_state = P5_SPIN_CCW;
        }
        break;

    case P5_SPIN_CCW:
        strcpy(display_line[LINE_1], "SPIN CCW3s");
        display_changed = TRUE;
        if (p5_timer >= TIME_3_SEC)
        {
            p5_timer = 0;
            All_Motors_Off();
            p5_state = P5_PAUSE_5;
        }
        break;

    case P5_PAUSE_5:
        strcpy(display_line[LINE_1], " PAUSE 2s ");
        display_changed = TRUE;
        if (p5_timer >= TIME_2_SEC)
        {
            p5_timer = 0;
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
