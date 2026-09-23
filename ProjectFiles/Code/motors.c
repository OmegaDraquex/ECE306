//==============================================================================
// File Name:    motors.c
// Description:  Source file containing motor configuration.
//
// Author:       Anthony Bianchi
// Date:         September 2026
// Built with:   Code Composer Studio v12+
// Globals:      None
//==============================================================================

//------------------------------------------------------------------------------
// Utilization
//------------------------------------------------------------------------------
// functions/defs go here
//------------------------------------------------------------------------------

#include "Include/macros.h"
#include "msp430.h"
#include "Include/functions.h"
#include <string.h>

extern char display_line[4][11];
extern volatile unsigned char display_changed;


//------------------------------------------------------------------------------
// Global Variable Declarations (State Machine & Timing)
//------------------------------------------------------------------------------
extern unsigned int cycle_time;
extern unsigned int time_change;


extern unsigned int cycle_time;
extern unsigned int time_change;
extern unsigned int delay_start;
extern unsigned int segment_count;
extern unsigned int right_motor_count;
extern unsigned int left_motor_count;
extern char state;
extern char event;

// Turns the motors off.
void All_Motors_Off(void){
    P6OUT &= ~(R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE);
}
// Turns the motors on in the forward direction.
void Forward(void){
    All_Motors_Off();
    P6OUT |= (R_FORWARD | L_FORWARD);
}
// Turns the motors on in the reverse direction.
void Reverse(void){
    All_Motors_Off();
    P6OUT |= (R_REVERSE | L_REVERSE);
}
// Turns the motors on to turn left.
void Left(void){
    All_Motors_Off();
    P6OUT |= (R_FORWARD | L_REVERSE);
}
// Turns the motors on to turn right.
void Right(void){
    All_Motors_Off();
    P6OUT |= (R_REVERSE | L_FORWARD);
}
void Run_Circle(void){
    switch(state){
        case WAIT:
            strcpy(display_line[0], "CIRCLE    "); // Display shape name
            display_changed = TRUE;
            wait_case();
            break;
        case START:
            start_case();
            break;
        case RUN:
            if(time_change){
                time_change = 0;
                // Run 2 circles
                if(segment_count <= (2 * CIRCLE_DISTANCE)){
                    if(right_motor_count++ >= RIGHT_COUNT_TIME_CIRCLE){
                        P6OUT &= ~R_FORWARD;
                    }
                    if(left_motor_count++ >= LEFT_COUNT_TIME_CIRCLE){
                        P6OUT &= ~L_FORWARD;
                    }
                    if(cycle_time >= WHEEL_COUNT_TIME){
                        cycle_time = 0;
                        right_motor_count = 0;
                        left_motor_count = 0;
                        segment_count++;
                        Forward_Move();
                    }
                } else {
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
            strcpy(display_line[0], "FIGURE 8  "); // Display shape name
            display_changed = TRUE;
            wait_case();
            break;
        case START:
            start_case();
            break;
        case RUN:
            if(time_change){
                time_change = 0;
                // 2 Figure-8s = 4 total circles (Right, Left, Right, Left)
                if(segment_count <= (4 * CIRCLE_DISTANCE)){
                    int current_circle = segment_count / CIRCLE_DISTANCE;
                    unsigned int r_target = RIGHT_COUNT_TIME_CIRCLE;
                    unsigned int l_target = LEFT_COUNT_TIME_CIRCLE;

                    // Swap the fast/slow wheel for alternate circles to reverse direction
                    if(current_circle % 2 == 1){
                        r_target = LEFT_COUNT_TIME_CIRCLE;
                        l_target = RIGHT_COUNT_TIME_CIRCLE;
                    }

                    if(right_motor_count++ >= r_target){
                        P6OUT &= ~R_FORWARD;
                    }
                    if(left_motor_count++ >= l_target){
                        P6OUT &= ~L_FORWARD;
                    }
                    if(cycle_time >= WHEEL_COUNT_TIME){
                        cycle_time = 0;
                        right_motor_count = 0;
                        left_motor_count = 0;
                        segment_count++;
                        Forward_Move();
                    }
                } else {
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
            strcpy(display_line[0], "TRIANGLE  "); // Display shape name
            display_changed = TRUE;
            wait_case();
            break;
        case START:
            start_case();
            break;
        case RUN:
            if(time_change){
                time_change = 0;
                // 2 Triangles = 6 straights and 6 turns total
                unsigned int total_segments = 6 * (TRIANGLE_LEG + TRIANGLE_TURN);
                
                if(segment_count <= total_segments){
                    unsigned int phase_count = segment_count % (TRIANGLE_LEG + TRIANGLE_TURN);
                    unsigned int r_target, l_target;

                    // Straight Leg Phase
                    if (phase_count < TRIANGLE_LEG) {
                        r_target = RIGHT_COUNT_TIME_TRIANGLE;
                        l_target = LEFT_COUNT_TIME_TRIANGLE;
                    } 
                    // Pivot Turn Phase (Right wheel stops, Left wheel drives)
                    else {
                        r_target = 0; 
                        l_target = LEFT_COUNT_TIME_TRIANGLE;
                    }

                    if(right_motor_count++ >= r_target){
                        P6OUT &= ~R_FORWARD;
                    }
                    if(left_motor_count++ >= l_target){
                        P6OUT &= ~L_FORWARD;
                    }
                    if(cycle_time >= WHEEL_COUNT_TIME){
                        cycle_time = 0;
                        right_motor_count = 0;
                        left_motor_count = 0;
                        segment_count++;
                        Forward_Move();
                    }
                } else {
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
    right_motor_count = 0;
    left_motor_count = 0;
    Forward_On();
    segment_count = 0;
    state = RUN;
}
void run_case(void){
    if(time_change){
        time_change = 0;
        if(segment_count <= TRAVEL_DISTANCE){
            if(right_motor_count++ >= RIGHT_COUNT_TIME){
                P6OUT &= ~R_FORWARD;
            }
            if(left_motor_count++ >= LEFT_COUNT_TIME){
                P6OUT &= ~L_FORWARD;
            }
            if(cycle_time >= WHEEL_COUNT_TIME){
                cycle_time = 0;
                right_motor_count = 0;
                left_motor_count = 0;
                segment_count++;
                Forward_Move();
         }
        }else{
            state = END;
            }
        }
}

void end_case(void){
    Forward_Off();
    state = WAIT;
    event = NONE;
}

void Forward_Move(void){
    Forward();
}

void Forward_On(void){
    Forward();
}

void Forward_Off(void){
    All_Motors_Off();
}


