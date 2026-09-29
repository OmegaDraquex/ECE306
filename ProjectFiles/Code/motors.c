//==============================================================================
// File Name:    motors.c
//==============================================================================

#include "Include/macros.h"
#include "msp430.h"
#include "Include/functions.h"
#include <string.h>

extern char display_line[4][11];
extern volatile unsigned char display_changed;

extern unsigned int cycle_time;
extern unsigned int time_change;
extern unsigned int delay_start;
extern unsigned int segment_count;
extern volatile char state;
extern volatile char event;

void Init_Motors_PWM(void) {
    // 1. Explicitly configure P6.1, P6.2, P6.3, P6.4 for Timer B3 Primary Module (PWM)
    P6SEL0 |=  (R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE);
    P6SEL1 &= ~(R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE);
    P6DIR  |=  (R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE);

    // 2. Set Timer B3 Period (8 MHz / 1000 = 8 kHz PWM frequency)
    TB3CCR0 = PWM_PERIOD - 1;

    // 3. Configure Output Mode 7 (Reset/Set) for all motor CCR channels
    TB3CCTL1 = OUTMOD_7;
    TB3CCTL2 = OUTMOD_7; // R_FORWARD (P6.1)
    TB3CCTL3 = OUTMOD_7; // R_REVERSE (P6.2)
    TB3CCTL4 = OUTMOD_7; // L_FORWARD (P6.3)
    TB3CCTL5 = OUTMOD_7; // L_REVERSE (P6.4)

    // 4. Initialize all duty cycles to 0
    RIGHT_FORWARD_SPEED = 0;
    RIGHT_REVERSE_SPEED = 0;
    LEFT_FORWARD_SPEED  = 0;
    LEFT_REVERSE_SPEED  = 0;

    // 5. Start Timer B3 in Up mode using SMCLK
    TB3CTL = TBSSEL__SMCLK | MC__UP | TBCLR;
}


void All_Motors_Off(void){
    RIGHT_FORWARD_SPEED = 0;
    RIGHT_REVERSE_SPEED = 0;
    LEFT_FORWARD_SPEED = 0;
    LEFT_REVERSE_SPEED = 0;
}

void Set_Right_Motor_Forward(unsigned int speed) {
    RIGHT_REVERSE_SPEED = 0; // Force opposing pin low FIRST
    RIGHT_FORWARD_SPEED = speed;
}

void Set_Left_Motor_Forward(unsigned int speed) {
    LEFT_REVERSE_SPEED = 0;  // Force opposing pin low FIRST
    LEFT_FORWARD_SPEED = speed;
}

void Set_Right_Motor_Reverse(unsigned int speed) {
    RIGHT_FORWARD_SPEED = 0; // Force opposing pin low FIRST
    RIGHT_REVERSE_SPEED = speed;
}

void Set_Left_Motor_Reverse(unsigned int speed) {
    LEFT_FORWARD_SPEED = 0;  // Force opposing pin low FIRST
    LEFT_REVERSE_SPEED = speed;
}


void wait_case(void){
    if(time_change){
        time_change = 0;
        if(delay_start++ >= WAITING2START){
            delay_start = 0;
            state = START;
        }
    }
}

void start_case(void){
    cycle_time = 0;
    segment_count = 0;
    state = RUN;
}

void end_case(void){
    All_Motors_Off();
    state = WAIT;
    event = NONE;
}

void Run_Straight(void){
    switch(state){
        case WAIT:
            wait_case();
            break;
        case START:
            start_case();
            break;
        case RUN:
            if(time_change){
                time_change = 0;

                Set_Right_Motor_Forward(RIGHT_PWM_STRAIGHT);
                Set_Left_Motor_Forward(LEFT_PWM_STRAIGHT);

                if(cycle_time++ >= WHEEL_COUNT_TIME){
                    cycle_time = 0;
                    segment_count++;
                }
                if(segment_count >= TRAVEL_DISTANCE){
                    state = END;
                }
            }
            break;
        case END:
            end_case();
            break;
        default:
            break;
    }
}

void Run_Circle(void){
    switch(state){
        case WAIT:
            strcpy(display_line[0], "CIRCLE    ");
            display_changed = TRUE;
            wait_case();
            break;
        case START:
            start_case();
            break;
        case RUN:
            if(time_change){
                time_change = 0;

                Set_Right_Motor_Forward(RIGHT_PWM_CIRCLE);
                Set_Left_Motor_Forward(LEFT_PWM_CIRCLE);

                if(cycle_time++ >= WHEEL_COUNT_TIME){
                    cycle_time = 0;
                    segment_count++;
                }
                if(segment_count >= (2 * CIRCLE_DISTANCE)){
                    state = END;
                }
            }
            break;
        case END:
            strcpy(display_line[0], "DONE      ");
            display_changed = TRUE;
            end_case();
            break;
        default:
            break;
    }
}

void Run_Figure8(void){
    switch(state){
        case WAIT:
            strcpy(display_line[0], "FIGURE 8  ");
            display_changed = TRUE;
            wait_case();
            break;
        case START:
            start_case();
            break;
        case RUN:
            if(time_change){
                time_change = 0;

                int current_circle = segment_count / CIRCLE_DISTANCE;
                if(current_circle % 2 == 0){
                    Set_Right_Motor_Forward(RIGHT_PWM_CIRCLE);
                    Set_Left_Motor_Forward(LEFT_PWM_CIRCLE);
                } else {
                    Set_Right_Motor_Forward(LEFT_PWM_CIRCLE);
                    Set_Left_Motor_Forward(RIGHT_PWM_CIRCLE);
                }

                if(cycle_time++ >= WHEEL_COUNT_TIME){
                    cycle_time = 0;
                    segment_count++;
                }
                if(segment_count >= (4 * CIRCLE_DISTANCE)){
                    state = END;
                }
            }
            break;
        case END:
            strcpy(display_line[0], "DONE      ");
            display_changed = TRUE;
            end_case();
            break;
        default:
            break;
    }
}

void Run_Triangle(void){
    switch(state){
        case WAIT:
            strcpy(display_line[0], "TRIANGLE  ");
            display_changed = TRUE;
            wait_case();
            break;
        case START:
            start_case();
            break;
        case RUN:
            if(time_change){
                time_change = 0;
                
                unsigned int phase_count = segment_count % (TRIANGLE_LEG + TRIANGLE_TURN);
                if (phase_count < TRIANGLE_LEG) {
                    Set_Right_Motor_Forward(RIGHT_PWM_TRIANGLE);
                    Set_Left_Motor_Forward(LEFT_PWM_TRIANGLE);
                } else {
                    Set_Right_Motor_Forward(RIGHT_PWM_TRIANGLE_TURN);
                    Set_Left_Motor_Forward(LEFT_PWM_TRIANGLE);
                }

                if(cycle_time++ >= WHEEL_COUNT_TIME){
                    cycle_time = 0;
                    segment_count++;
                }

                unsigned int total_segments = 6 * (TRIANGLE_LEG + TRIANGLE_TURN);
                if(segment_count >= total_segments){
                    state = END;
                }
            }
            break;
        case END:
            strcpy(display_line[0], "DONE      ");
            display_changed = TRUE;
            end_case();
            break;
        default:
            break;
    }
}

void Run_Straight_Accel(void){
    static unsigned int current_speed = 200;
    static unsigned int step_timer = 0;

    switch(state){
        case WAIT:
            strcpy(display_line[0], "RAMP TEST ");
            display_changed = TRUE;
            wait_case();
            break;

        case START:
            start_case();
            current_speed = 200;
            step_timer = 0; // Reset our local delay timer
            break;

        case RUN:
            if(time_change){
                time_change = 0;

                Set_Right_Motor_Forward(current_speed);
                Set_Left_Motor_Forward(current_speed);

                // 200 ticks at 5ms per tick = 1 full second per speed level
                if(++step_timer >= 200){
                    step_timer = 0;
                    current_speed += 100;

                    // Stop once we exceed 90% duty cycle
                    if(current_speed > 900){
                        state = END;
                    }
                }
            }
            break;

        case END:
            strcpy(display_line[0], "DONE      ");
            display_changed = TRUE;
            end_case();
            break;

        default:
            break;
    }
}


void Run_Wheel_Test(void){
    switch(state){
        case WAIT:
            strcpy(display_line[0], "TEST L/R  ");
            display_changed = TRUE;
            wait_case();
            break;

        case START:
            start_case();
            break;

        case RUN:
            if(time_change){
                time_change = 0;

                // Phase 1: Left Motor Only (0 to 2 seconds)
                if (segment_count < 40) {
                    if (segment_count == 0 && cycle_time == 0) {
                        strcpy(display_line[0], "LEFT ONLY ");
                        display_changed = TRUE;
                    }
                    Set_Left_Motor_Forward(600);
                    Set_Right_Motor_Forward(0);
                }
                // Phase 2: Right Motor Only (2 to 4 seconds)
                else if (segment_count < 80) {
                    if (segment_count == 40 && cycle_time == 0) {
                        strcpy(display_line[0], "RIGHT ONLY");
                        display_changed = TRUE;
                    }
                    Set_Left_Motor_Forward(0);
                    Set_Right_Motor_Forward(600);
                }
                // End Test
                else {
                    state = END;
                }

                if(cycle_time++ >= WHEEL_COUNT_TIME){
                    cycle_time = 0;
                    segment_count++;
                }
            }
            break;

        case END:
            strcpy(display_line[0], "DONE      ");
            display_changed = TRUE;
            end_case();
            break;

        default:
            break;
    }
}

