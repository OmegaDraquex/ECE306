//==============================================================================
// File Name:    motors.c
// Description:  Motor PWM control, H-Bridge safety checking, and Project 5
//               timed motion sequencing.
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#include "Include/macros.h"
#include "msp430.h"
#include "Include/functions.h"
#include "Include/ports.h"
#include <string.h>

extern char display_line[4][11];
extern volatile unsigned char display_changed;
extern volatile unsigned char time_change;

// Sequence control variables
unsigned int p5_state = P5_WAIT_START;
unsigned int p5_timer = 0;

//------------------------------------------------------------------------------
// Function: Init_Motors_PWM
// Description: Configures Port 6 pins and Timer B3 channels for motor PWM.
//------------------------------------------------------------------------------
void Init_Motors_PWM(void)
{
    P6SEL0 |=  (R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE);
    P6SEL1 &= ~(R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE);
    P6DIR  |=  (R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE);

    TB3CCR0 = PWM_PERIOD - 1;

    TB3CCTL1 = OUTMOD_7;
    TB3CCTL2 = OUTMOD_7; // LEFT_FORWARD  (TB3CCR2)
    TB3CCTL3 = OUTMOD_7; // LEFT_REVERSE  (TB3CCR3)
    TB3CCTL4 = OUTMOD_7; // RIGHT_FORWARD (TB3CCR4)
    TB3CCTL5 = OUTMOD_7; // RIGHT_REVERSE (TB3CCR5)

    All_Motors_Off();

    TB3CTL = TBSSEL__SMCLK | MC__UP | TBCLR;
}

//------------------------------------------------------------------------------
// Function: All_Motors_Off
// Description: Sets all PWM duty cycles to 0 to safely de-energize the H-Bridge.
//------------------------------------------------------------------------------
void All_Motors_Off(void)
{
    RIGHT_FORWARD_SPEED = 0;
    RIGHT_REVERSE_SPEED = 0;
    LEFT_FORWARD_SPEED  = 0;
    LEFT_REVERSE_SPEED  = 0;
}

// Low-level individual motor drivers with opposing-channel lockout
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

// High-level movement primitives
void Move_Forward(unsigned int left_speed, unsigned int right_speed)
{
    All_Motors_Off();
    Set_Left_Motor_Forward(left_speed);
    Set_Right_Motor_Forward(right_speed);
}

void Move_Reverse(unsigned int left_speed, unsigned int right_speed)
{
    All_Motors_Off();
    Set_Left_Motor_Reverse(left_speed);
    Set_Right_Motor_Reverse(right_speed);
}

void Spin_Clockwise(unsigned int left_speed, unsigned int right_speed)
{
    All_Motors_Off();
    Set_Left_Motor_Forward(left_speed);
    Set_Right_Motor_Reverse(right_speed);
}

void Spin_Counterclockwise(unsigned int left_speed, unsigned int right_speed)
{
    All_Motors_Off();
    Set_Left_Motor_Reverse(left_speed);
    Set_Right_Motor_Forward(right_speed);
}

//------------------------------------------------------------------------------
// Function: Check_Motor_Safety
// Description: Hardware safety monitor required by Project 5 Notes (Step 12).
//              Checks Port 6 input pins to verify forward and reverse signals
//              are never high at the same time. If shoot-through is detected,
//              it forces all motor duty cycles to zero and lights the RED LED.
//------------------------------------------------------------------------------
void Check_Motor_Safety(void)
{
    // Left wheel shoot-through check
    if ((P6IN & L_FORWARD) && (P6IN & L_REVERSE))
    {
        All_Motors_Off();
        P1OUT |= RED_LED;
    }

    // Right wheel shoot-through check
    if ((P6IN & R_FORWARD) && (P6IN & R_REVERSE))
    {
        All_Motors_Off();
        P1OUT |= RED_LED;
    }
}

//------------------------------------------------------------------------------
// Function: Run_Project_5
// Description: Executes the exact 5-stage timed sequence defined in Project 5:
//              1. Forward 1s, Pause 1s
//              2. Reverse 2s, Pause 1s
//              3. Forward 1s, Pause 1s (returns to start)
//              4. Spin CW 3s, Pause 2s
//              5. Spin CCW 3s, Pause 2s
//              6. Done
//------------------------------------------------------------------------------
void Run_Project_5(void)
{
    if (!time_change)
    {
        return;
    }
    time_change = 0; // Consume the 5ms interrupt tick
    p5_timer++;

    switch (p5_state)
    {
    case P5_WAIT_START:
        strcpy(display_line[0], "WAIT START");
        strcpy(display_line[1], "PROJECT 05");
        display_changed = TRUE;
        All_Motors_Off();
        if (p5_timer >= TIME_1_SEC) // 1s start delay
        {
            p5_timer = 0;
            Move_Forward(FWD_SPEED_LEFT, FWD_SPEED_RIGHT);
            p5_state = P5_FWD_1;
        }
        break;

    case P5_FWD_1: // 1. Travel forward for 1 second
        strcpy(display_line[0], "FORWARD 1s");
        display_changed = TRUE;
        if (p5_timer >= TIME_1_SEC)
        {
            p5_timer = 0;
            All_Motors_Off();
            p5_state = P5_PAUSE_1;
        }
        break;

    case P5_PAUSE_1: // Pause for 1 second
        strcpy(display_line[0], " PAUSE 1s ");
        display_changed = TRUE;
        if (p5_timer >= TIME_1_SEC)
        {
            p5_timer = 0;
            Move_Reverse(REV_SPEED_LEFT, REV_SPEED_RIGHT);
            p5_state = P5_REV_2;
        }
        break;

    case P5_REV_2: // 2. Travel reverse for 2 seconds
        strcpy(display_line[0], "REVERSE 2s");
        display_changed = TRUE;
        if (p5_timer >= TIME_2_SEC)
        {
            p5_timer = 0;
            All_Motors_Off();
            p5_state = P5_PAUSE_2;
        }
        break;

    case P5_PAUSE_2: // Pause for 1 second
        strcpy(display_line[0], " PAUSE 1s ");
        display_changed = TRUE;
        if (p5_timer >= TIME_1_SEC)
        {
            p5_timer = 0;
            Move_Forward(FWD_SPEED_LEFT, FWD_SPEED_RIGHT);
            p5_state = P5_FWD_2;
        }
        break;

    case P5_FWD_2: // 3. Travel forward for 1 second (back to start)
        strcpy(display_line[0], "FORWARD 1s");
        display_changed = TRUE;
        if (p5_timer >= TIME_1_SEC)
        {
            p5_timer = 0;
            All_Motors_Off();
            p5_state = P5_PAUSE_3;
        }
        break;

    case P5_PAUSE_3: // Pause for 1 second
        strcpy(display_line[0], " PAUSE 1s ");
        display_changed = TRUE;
        if (p5_timer >= TIME_1_SEC)
        {
            p5_timer = 0;
            Spin_Clockwise(SPIN_SPEED_LEFT, SPIN_SPEED_RIGHT);
            p5_state = P5_SPIN_CW;
        }
        break;

    case P5_SPIN_CW: // 4. Spin clockwise for 3 seconds
        strcpy(display_line[0], "SPIN CW 3s");
        display_changed = TRUE;
        if (p5_timer >= TIME_3_SEC)
        {
            p5_timer = 0;
            All_Motors_Off();
            p5_state = P5_PAUSE_4;
        }
        break;

    case P5_PAUSE_4: // Pause for 2 seconds
        strcpy(display_line[0], " PAUSE 2s ");
        display_changed = TRUE;
        if (p5_timer >= TIME_2_SEC)
        {
            p5_timer = 0;
            Spin_Counterclockwise(SPIN_SPEED_LEFT, SPIN_SPEED_RIGHT);
            p5_state = P5_SPIN_CCW;
        }
        break;

    case P5_SPIN_CCW: // 5. Spin counterclockwise for 3 seconds
        strcpy(display_line[0], "SPIN CCW3s");
        display_changed = TRUE;
        if (p5_timer >= TIME_3_SEC)
        {
            p5_timer = 0;
            All_Motors_Off();
            p5_state = P5_PAUSE_5;
        }
        break;

    case P5_PAUSE_5: // Pause for 2 seconds
        strcpy(display_line[0], " PAUSE 2s ");
        display_changed = TRUE;
        if (p5_timer >= TIME_2_SEC)
        {
            p5_timer = 0;
            p5_state = P5_DONE;
        }
        break;

    case P5_DONE: // End of sequence
        strcpy(display_line[0], "  FINISHED");
        display_changed = TRUE;
        All_Motors_Off();
        break;

    default:
        All_Motors_Off();
        p5_state = P5_WAIT_START;
        break;
    }
}