//==============================================================================
// File Name: motors.c
// Description: Motor PWM generation via Timer B3, H-Bridge shoot-through &
//              back-EMF reversal dead-time protection, 2x 18650 battery-
//              compensated kinematic time math engine, and autonomous state
//              machine for Project 7 / Project 8 navigation.
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "Include/macros.h"
#include "msp430.h"
#include "Include/functions.h"
#include "Include/ports.h"
#include "Include/sensor.h"
#include <string.h>

extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern volatile unsigned char display_changed;
extern volatile unsigned int time_ticks_5ms;
extern volatile char event;

extern volatile unsigned int p7_time_tenths;
extern volatile unsigned char p7_clock_running;

// Project 7 sequence control & kinematic time-tracking variables
volatile unsigned char p7_state = P7_IDLE;
volatile unsigned int p7_timer = STARTCOUNT;
volatile unsigned int circle_lap_ticks = STARTCOUNT;
unsigned long circle_progress_units = STARTCOUNT;
unsigned int measured_intercept_ticks = P7_EXIT_DRIVE_TICKS;
unsigned int align_forward_ticks = STARTCOUNT;
unsigned char circle_direction = DIR_CCW;
unsigned char last_line_side = DETECTOR_LEFT;
static unsigned char line_first_detected = DETECTOR_NONE;

// Live battery-compensated time targets (recomputed from 2x 18650 voltage)
unsigned int dynamic_net_volt          = P7_REF_NET_VOLT;
unsigned int dynamic_intercept_decel   = P7_INTERCEPT_DECEL_TICKS;
unsigned int dynamic_turn_init_max     = P7_TURN_INIT_MAX_TICKS;
unsigned int dynamic_step_timeout      = P7_STEP_TIMEOUT_TICKS;
unsigned int dynamic_exit_turn_ticks   = P7_EXIT_TURN_TICKS;
unsigned int dynamic_exit_drive_ticks  = P7_EXIT_DRIVE_TICKS;

// Low-level H-Bridge polarity & dead-time state tracking
unsigned char left_bridge_dir       = MOTOR_DIR_OFF;
unsigned char right_bridge_dir      = MOTOR_DIR_OFF;
static unsigned int  left_deadtime_start   = STARTCOUNT;
static unsigned int  right_deadtime_start  = STARTCOUNT;
static unsigned char left_in_deadtime      = FALSE;
static unsigned char right_in_deadtime     = FALSE;

//------------------------------------------------------------------------------
// Function: Update_Project7_Time_Math
// Description: Computes voltage-compensated maneuver durations from the live
//              2x 18650 battery voltage (bat_voltage_hundredths).
//------------------------------------------------------------------------------
void Update_Project7_Time_Math(void)
{
    static unsigned int last_computed_bat = 0xFFFF;
    static unsigned int last_computed_intercept = 0xFFFF;
    unsigned int clamped_bat = bat_voltage_hundredths;
    unsigned int scaled_exit_drive;

    if (clamped_bat < P7_BAT_CLAMP_MIN)
    {
        clamped_bat = (clamped_bat == RESET_STATE) ? P7_REF_BAT_HUNDREDTHS : P7_BAT_CLAMP_MIN;
    }
    else if (clamped_bat > P7_BAT_CLAMP_MAX)
    {
        clamped_bat = P7_BAT_CLAMP_MAX;
    }

    if ((clamped_bat == last_computed_bat) && (measured_intercept_ticks == last_computed_intercept))
    {
        return;
    }
    last_computed_bat = clamped_bat;
    last_computed_intercept = measured_intercept_ticks;

    dynamic_net_volt = clamped_bat - P7_MOTOR_DEADZONE_HUNDREDTHS;

    dynamic_intercept_decel = (unsigned int)(((unsigned long)P7_INTERCEPT_DECEL_TICKS * P7_REF_NET_VOLT) / dynamic_net_volt);
    dynamic_turn_init_max   = (unsigned int)(((unsigned long)P7_TURN_INIT_MAX_TICKS   * P7_REF_NET_VOLT) / dynamic_net_volt);
    dynamic_step_timeout    = (unsigned int)(((unsigned long)P7_STEP_TIMEOUT_TICKS    * P7_REF_NET_VOLT) / dynamic_net_volt);
    dynamic_exit_turn_ticks = (unsigned int)(((unsigned long)P7_EXIT_TURN_TICKS       * P7_REF_NET_VOLT) / dynamic_net_volt);

    scaled_exit_drive = (unsigned int)(((unsigned long)P7_EXIT_DRIVE_TICKS * P7_REF_NET_VOLT) / dynamic_net_volt);
    dynamic_exit_drive_ticks = (scaled_exit_drive + measured_intercept_ticks) >> SHIFT_DIV_2;

    if (dynamic_exit_drive_ticks < P7_EXIT_DRIVE_MIN_TICKS)
    {
        dynamic_exit_drive_ticks = P7_EXIT_DRIVE_MIN_TICKS;
    }
    else if (dynamic_exit_drive_ticks > P7_EXIT_DRIVE_MAX_TICKS)
    {
        dynamic_exit_drive_ticks = P7_EXIT_DRIVE_MAX_TICKS;
    }
}

//------------------------------------------------------------------------------
// Function: Init_Motors_PWM
// Description: Configures Timer B3 Capture/Compare registers for 8 kHz PWM.
//------------------------------------------------------------------------------
void Init_Motors_PWM(void)
{
    P6SEL0 |= (LCD_BACKLITE | R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE);
    P6SEL1 &= ~(LCD_BACKLITE | R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE);
    P6DIR  |= (LCD_BACKLITE | R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE);

    TB3CCR0 = PWM_PERIOD - PWM_ONE_OFFSET;

    TB3CCTL1 = OUTMOD_7; // LCD_BACKLITE_SPEED (TB3CCR1) - 8 kHz PWM dimming
    TB3CCR1  = LCD_BACKLITE_DIM; // 25% duty cycle to conserve battery power

    TB3CCTL2 = OUTMOD_7; // LEFT_FORWARD_SPEED  (TB3CCR2)
    TB3CCTL3 = OUTMOD_7; // LEFT_REVERSE_SPEED  (TB3CCR3)
    TB3CCTL4 = OUTMOD_7; // RIGHT_FORWARD_SPEED (TB3CCR4)
    TB3CCTL5 = OUTMOD_7; // RIGHT_REVERSE_SPEED (TB3CCR5)

    All_Motors_Off();

    TB3CTL = TBSSEL__SMCLK | MC__UP | TBCLR;
}

//------------------------------------------------------------------------------
// Function: All_Motors_Off
// Description: Sets all four H-Bridge PWM duty cycles to zero.
//------------------------------------------------------------------------------
void All_Motors_Off(void)
{
    RIGHT_FORWARD_SPEED = WHEEL_OFF;
    RIGHT_REVERSE_SPEED = WHEEL_OFF;
    LEFT_FORWARD_SPEED  = WHEEL_OFF;
    LEFT_REVERSE_SPEED  = WHEEL_OFF;
    left_bridge_dir     = MOTOR_DIR_OFF;
    right_bridge_dir    = MOTOR_DIR_OFF;
    left_in_deadtime    = FALSE;
    right_in_deadtime   = FALSE;
}

//------------------------------------------------------------------------------
// Low-Level Motor Drive Primitives with Automatic Reversal Dead-Time Protection
//------------------------------------------------------------------------------
void Set_Right_Motor_Forward(unsigned int speed)
{
    RIGHT_REVERSE_SPEED = WHEEL_OFF;

    if (speed == WHEEL_OFF)
    {
        RIGHT_FORWARD_SPEED = WHEEL_OFF;
        right_bridge_dir = MOTOR_DIR_OFF;
        right_in_deadtime = FALSE;
        return;
    }

    if (right_bridge_dir == MOTOR_DIR_REV)
    {
        right_bridge_dir = MOTOR_DIR_OFF;
        right_in_deadtime = TRUE;
        right_deadtime_start = time_ticks_5ms;
        RIGHT_FORWARD_SPEED = WHEEL_OFF;
        return;
    }

    if (right_in_deadtime)
    {
        if ((time_ticks_5ms - right_deadtime_start) < P7_DEADTIME_TICKS)
        {
            RIGHT_FORWARD_SPEED = WHEEL_OFF;
            return;
        }
        right_in_deadtime = FALSE;
    }

    RIGHT_FORWARD_SPEED = speed;
    right_bridge_dir = MOTOR_DIR_FWD;
}

void Set_Left_Motor_Forward(unsigned int speed)
{
    LEFT_REVERSE_SPEED = WHEEL_OFF;

    if (speed == WHEEL_OFF)
    {
        LEFT_FORWARD_SPEED = WHEEL_OFF;
        left_bridge_dir = MOTOR_DIR_OFF;
        left_in_deadtime = FALSE;
        return;
    }

    if (left_bridge_dir == MOTOR_DIR_REV)
    {
        left_bridge_dir = MOTOR_DIR_OFF;
        left_in_deadtime = TRUE;
        left_deadtime_start = time_ticks_5ms;
        LEFT_FORWARD_SPEED = WHEEL_OFF;
        return;
    }

    if (left_in_deadtime)
    {
        if ((time_ticks_5ms - left_deadtime_start) < P7_DEADTIME_TICKS)
        {
            LEFT_FORWARD_SPEED = WHEEL_OFF;
            return;
        }
        left_in_deadtime = FALSE;
    }

    LEFT_FORWARD_SPEED = speed;
    left_bridge_dir = MOTOR_DIR_FWD;
}

void Set_Right_Motor_Reverse(unsigned int speed)
{
    RIGHT_FORWARD_SPEED = WHEEL_OFF;

    if (speed == WHEEL_OFF)
    {
        RIGHT_REVERSE_SPEED = WHEEL_OFF;
        right_bridge_dir = MOTOR_DIR_OFF;
        right_in_deadtime = FALSE;
        return;
    }

    if (right_bridge_dir == MOTOR_DIR_FWD)
    {
        right_bridge_dir = MOTOR_DIR_OFF;
        right_in_deadtime = TRUE;
        right_deadtime_start = time_ticks_5ms;
        RIGHT_REVERSE_SPEED = WHEEL_OFF;
        return;
    }

    if (right_in_deadtime)
    {
        if ((time_ticks_5ms - right_deadtime_start) < P7_DEADTIME_TICKS)
        {
            RIGHT_REVERSE_SPEED = WHEEL_OFF;
            return;
        }
        right_in_deadtime = FALSE;
    }

    RIGHT_REVERSE_SPEED = speed;
    right_bridge_dir = MOTOR_DIR_REV;
}

void Set_Left_Motor_Reverse(unsigned int speed)
{
    LEFT_FORWARD_SPEED = WHEEL_OFF;

    if (speed == WHEEL_OFF)
    {
        LEFT_REVERSE_SPEED = WHEEL_OFF;
        left_bridge_dir = MOTOR_DIR_OFF;
        left_in_deadtime = FALSE;
        return;
    }

    if (left_bridge_dir == MOTOR_DIR_FWD)
    {
        left_bridge_dir = MOTOR_DIR_OFF;
        left_in_deadtime = TRUE;
        left_deadtime_start = time_ticks_5ms;
        LEFT_REVERSE_SPEED = WHEEL_OFF;
        return;
    }

    if (left_in_deadtime)
    {
        if ((time_ticks_5ms - left_deadtime_start) < P7_DEADTIME_TICKS)
        {
            LEFT_REVERSE_SPEED = WHEEL_OFF;
            return;
        }
        left_in_deadtime = FALSE;
    }

    LEFT_REVERSE_SPEED = speed;
    left_bridge_dir = MOTOR_DIR_REV;
}

//------------------------------------------------------------------------------
// High-Level Motion Primitives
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
    Set_Right_Motor_Forward(WHEEL_OFF);
    Set_Left_Motor_Forward(outside_speed);
}

void Pivot_Left(unsigned int outside_speed)
{
    Set_Left_Motor_Forward(WHEEL_OFF);
    Set_Right_Motor_Forward(outside_speed);
}

//------------------------------------------------------------------------------
// Function: Check_Motor_Safety
// Description: Verifies shoot-through protection on both H-Bridges.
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
// PROJECT 7: Autonomous Black Line Circle Navigation
//==============================================================================

void Start_Project_7(void)
{
    All_Motors_Off();
    Emitter_On();
    Set_DAC_Target(DAC_CRUISE_VALUE);

    p7_timer                 = STARTCOUNT;
    circle_lap_ticks         = STARTCOUNT;
    circle_progress_units    = STARTCOUNT;
    measured_intercept_ticks = P7_EXIT_DRIVE_TICKS;
    align_forward_ticks      = STARTCOUNT;
    p7_time_tenths           = STARTCOUNT;
    p7_clock_running         = TRUE;
    line_first_detected      = DETECTOR_NONE;
    circle_direction         = DIR_CCW;
    last_line_side           = DETECTOR_LEFT;

    Update_Project7_Time_Math();

    p7_state        = P7_WAITING_START;
    event           = PROJECT7_RUN;
    display_changed = TRUE;
}

void Stop_Project_7(void)
{
    All_Motors_Off();
    Set_DAC_Target(DAC_BRAKE_VALUE);
    Emitter_Off();
    p7_clock_running = FALSE;
    p7_state         = P7_STOPPED;
    P1OUT           &= ~RED_LED;
    display_changed  = TRUE;
}

void Run_Project_7(void)
{
    static unsigned int last_ticks = STARTCOUNT;
    static unsigned char walk_cycle = STARTCOUNT;
    static unsigned char was_offline = FALSE;
    static unsigned char gentle_mod_toggle = STARTCOUNT;
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed_ticks = current_ticks - last_ticks;
    unsigned char line_pos;
    unsigned char tick_weight;
    unsigned long scaled_progress_delta;
    unsigned int adc_l_det;
    unsigned int adc_r_det;

    if (elapsed_ticks == RESET_STATE)
    {
        return;
    }
    last_ticks = current_ticks;
    p7_timer  += elapsed_ticks;

    Update_Project7_Time_Math();
    Get_Line_Sensors_Atomic(&adc_l_det, &adc_r_det);

    switch (p7_state)
    {
        case P7_IDLE:
            All_Motors_Off();
            break;

        case P7_WAITING_START:
            All_Motors_Off();
            if (p7_timer >= TIME_5_SEC)
            {
                p7_timer            = STARTCOUNT;
                walk_cycle          = STARTCOUNT;
                was_offline         = FALSE;
                align_forward_ticks = STARTCOUNT;
                line_first_detected = DETECTOR_NONE;

                Set_DAC_Target(DAC_CRUISE_VALUE);
                Move_Forward(P7_INTERCEPT_SPEED_L, P7_INTERCEPT_SPEED_R);
                p7_state = P7_INTERCEPTING;
                display_changed = TRUE;
            }
            break;

        case P7_INTERCEPTING:
            Move_Forward(P7_INTERCEPT_SPEED_L, P7_INTERCEPT_SPEED_R);

            if (p7_timer >= P7_INTERCEPT_BLIND_TICKS)
            {
                if ((p7_timer >= dynamic_intercept_decel) ||
                    (adc_l_det >= thresh_gray_left) ||
                    (adc_r_det >= thresh_gray_right))
                {
                    Set_DAC_Target(DAC_CREEP_VALUE);
                }

                if ((adc_l_det >= thresh_black_left) &&
                    (line_first_detected == DETECTOR_NONE))
                {
                    line_first_detected = DETECTOR_LEFT;
                }
                else if ((adc_r_det >= thresh_black_right) &&
                         (line_first_detected == DETECTOR_NONE))
                {
                    line_first_detected = DETECTOR_RIGHT;
                }

                if ((adc_l_det >= thresh_black_left) ||
                    (adc_r_det >= thresh_black_right))
                {
                    if (line_first_detected == DETECTOR_NONE)
                    {
                        line_first_detected = (adc_l_det >= adc_r_det)
                                              ? DETECTOR_LEFT : DETECTOR_RIGHT;
                    }

                    if (line_first_detected == DETECTOR_RIGHT)
                    {
                        circle_direction = DIR_CW;
                        last_line_side   = DETECTOR_RIGHT;
                    }
                    else
                    {
                        circle_direction = DIR_CCW;
                        last_line_side   = DETECTOR_LEFT;
                    }

                    measured_intercept_ticks = p7_timer;
                    Update_Project7_Time_Math();

                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    p7_timer = STARTCOUNT;
                    p7_state = P7_BRAKE_PULSE;
                }
            }
            break;

        case P7_BRAKE_PULSE:
            if (p7_timer < P7_DEADTIME_TICKS)
            {
                All_Motors_Off();
            }
            else if ((adc_l_det >= thresh_black_left) ||
                     (adc_r_det >= thresh_black_right) ||
                     (p7_timer >= (P7_DEADTIME_TICKS + P7_SMART_BRAKE_TICKS)))
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_CRUISE_VALUE);
                p7_timer = STARTCOUNT;
                p7_state = P7_WAIT_AT_LINE;
                display_changed = TRUE;
            }
            else
            {
                Move_Reverse(P7_BRAKE_SPEED_L, P7_BRAKE_SPEED_R);
            }
            break;

        case P7_WAIT_AT_LINE:
            All_Motors_Off();
            if (p7_timer >= P7_LINE_PAUSE_TICKS)
            {
                p7_timer = STARTCOUNT;
                walk_cycle = STARTCOUNT;

                if (circle_direction == DIR_CW)
                {
                    Spin_Clockwise(P7_TURN_SPIN_SPEED_L, P7_TURN_SPIN_SPEED_R);
                }
                else
                {
                    Spin_Counterclockwise(P7_TURN_SPIN_SPEED_L, P7_TURN_SPIN_SPEED_R);
                }
                p7_state = P7_TURNING_INIT;
                display_changed = TRUE;
            }
            break;

        case P7_TURNING_INIT:
            if (p7_timer >= P7_TURN_INIT_MIN_TICKS)
            {
                unsigned char aligned_sensor_black = (circle_direction == DIR_CW)
                    ? (adc_r_det >= thresh_black_right)
                    : (adc_l_det >= thresh_black_left);

                if (aligned_sensor_black || (p7_timer >= dynamic_turn_init_max))
                {
                    All_Motors_Off();
                    p7_timer = STARTCOUNT;
                    walk_cycle = STARTCOUNT;

                    if (circle_direction == DIR_CW)
                    {
                        Set_Left_Motor_Forward(P7_STEP_SPEED_L);
                        Set_Right_Motor_Forward(WHEEL_OFF);
                    }
                    else
                    {
                        Set_Right_Motor_Forward(P7_STEP_SPEED_R);
                        Set_Left_Motor_Forward(WHEEL_OFF);
                    }
                    p7_state = P7_STEP_OUTER_WHEEL;
                }
            }
            break;

        case P7_STEP_OUTER_WHEEL:
        {
            unsigned char outer_sees_white = (circle_direction == DIR_CW)
                ? (adc_l_det < thresh_black_left)
                : (adc_r_det < thresh_black_right);

            align_forward_ticks += elapsed_ticks;

            if ((outer_sees_white && (p7_timer >= P7_STEP_MIN_TICKS)) ||
                (p7_timer >= dynamic_step_timeout))
            {
                All_Motors_Off();
                p7_timer = STARTCOUNT;

                if (circle_direction == DIR_CW)
                {
                    Set_Right_Motor_Forward(P7_STEP_SPEED_R);
                    Set_Left_Motor_Forward(WHEEL_OFF);
                }
                else
                {
                    Set_Left_Motor_Forward(P7_STEP_SPEED_L);
                    Set_Right_Motor_Forward(WHEEL_OFF);
                }
                p7_state = P7_STEP_INNER_WHEEL;
            }
        }
        break;

        case P7_STEP_INNER_WHEEL:
        {
            unsigned char inner_sees_black = (circle_direction == DIR_CW)
                ? (adc_r_det >= thresh_black_right)
                : (adc_l_det >= thresh_black_left);

            align_forward_ticks += elapsed_ticks;

            if ((inner_sees_black && (p7_timer >= P7_STEP_MIN_TICKS)) ||
                (p7_timer >= dynamic_step_timeout))
            {
                All_Motors_Off();
                p7_timer = STARTCOUNT;
                walk_cycle++;

                unsigned char both_black = (adc_l_det >= thresh_black_left) &&
                                           (adc_r_det >= thresh_black_right);

                if (both_black || (walk_cycle >= P7_MAX_WALK_CYCLES))
                {
                    unsigned int credit_ticks = align_forward_ticks >> SHIFT_DIV_2;
                    if (credit_ticks > P7_MAX_ALIGN_CREDIT_TICKS)
                    {
                        credit_ticks = P7_MAX_ALIGN_CREDIT_TICKS;
                    }
                    circle_lap_ticks      = credit_ticks;
                    circle_progress_units = (unsigned long)credit_ticks << SHIFT_DIV_4;
                    p7_timer              = STARTCOUNT;
                    was_offline           = FALSE;
                    gentle_mod_toggle     = STARTCOUNT;
                    Set_DAC_Target(DAC_CRUISE_VALUE);
                    p7_state              = P7_CIRCLING;
                    display_changed       = TRUE;
                }
                else
                {
                    if (circle_direction == DIR_CW)
                    {
                        Set_Left_Motor_Forward(P7_STEP_SPEED_L);
                        Set_Right_Motor_Forward(WHEEL_OFF);
                    }
                    else
                    {
                        Set_Right_Motor_Forward(P7_STEP_SPEED_R);
                        Set_Left_Motor_Forward(WHEEL_OFF);
                    }
                    p7_state = P7_STEP_OUTER_WHEEL;
                }
            }
        }
        break;

        case P7_CIRCLING:
            line_pos = Evaluate_Line_Position();
            gentle_mod_toggle = (gentle_mod_toggle + ONE_TIME_VAL) & P7_GENTLE_MOD_MASK;

            switch (line_pos)
            {
                case LINE_CENTER:
                    was_offline = FALSE;
                    tick_weight = PROGRESS_WEIGHT_STRAIGHT;
                    Move_Forward(P7_FOLLOW_BASE_L, P7_FOLLOW_BASE_R);
                    break;

                case LINE_LEFT:
                    was_offline = FALSE;
                    last_line_side = DETECTOR_LEFT;
                    tick_weight = PROGRESS_WEIGHT_PIVOT;
                    Move_Forward(P7_FOLLOW_PIVOT_OFF, P7_FOLLOW_FAST_R);
                    break;

                case LINE_RIGHT:
                    was_offline = FALSE;
                    last_line_side = DETECTOR_RIGHT;
                    tick_weight = PROGRESS_WEIGHT_PIVOT;
                    Move_Forward(P7_FOLLOW_FAST_L, P7_FOLLOW_PIVOT_OFF);
                    break;

                case LINE_GRAY_LEFT:
                    was_offline = FALSE;
                    last_line_side = DETECTOR_LEFT;
                    if (gentle_mod_toggle == RESET_STATE)
                    {
                        tick_weight = PROGRESS_WEIGHT_STRAIGHT;
                        Move_Forward(P7_FOLLOW_BASE_L, P7_FOLLOW_BASE_R);
                    }
                    else
                    {
                        tick_weight = PROGRESS_WEIGHT_PIVOT;
                        Move_Forward(P7_FOLLOW_PIVOT_OFF, P7_FOLLOW_FAST_R);
                    }
                    break;

                case LINE_GRAY_RIGHT:
                    was_offline = FALSE;
                    last_line_side = DETECTOR_RIGHT;
                    if (gentle_mod_toggle == RESET_STATE)
                    {
                        tick_weight = PROGRESS_WEIGHT_STRAIGHT;
                        Move_Forward(P7_FOLLOW_BASE_L, P7_FOLLOW_BASE_R);
                    }
                    else
                    {
                        tick_weight = PROGRESS_WEIGHT_PIVOT;
                        Move_Forward(P7_FOLLOW_FAST_L, P7_FOLLOW_PIVOT_OFF);
                    }
                    break;

                case LINE_NONE:
                default:
                    tick_weight = PROGRESS_WEIGHT_STOPPED;
                    if (!was_offline)
                    {
                        was_offline = TRUE;
                        p7_timer = STARTCOUNT;
                        All_Motors_Off();
                    }
                    else if (p7_timer < P7_DEADTIME_TICKS)
                    {
                        All_Motors_Off();
                    }
                    else
                    {
                        if (last_line_side == DETECTOR_LEFT)
                        {
                            Set_Left_Motor_Reverse(P7_RECOVERY_REV_L);
                            Set_Right_Motor_Forward(P7_RECOVERY_FWD_R);
                        }
                        else
                        {
                            Set_Left_Motor_Forward(P7_RECOVERY_FWD_L);
                            Set_Right_Motor_Reverse(P7_RECOVERY_REV_R);
                        }
                    }
                    break;
            }

            if (tick_weight > PROGRESS_WEIGHT_STOPPED)
            {
                scaled_progress_delta = ((unsigned long)elapsed_ticks * tick_weight * dynamic_net_volt) / P7_REF_NET_VOLT;
                circle_progress_units += scaled_progress_delta;
                circle_lap_ticks = (unsigned int)(circle_progress_units >> SHIFT_DIV_4);
            }

            if (circle_progress_units >= P7_TWO_LAPS_UNITS)
            {
                All_Motors_Off();
                p7_timer = STARTCOUNT;
                p7_state = P7_OFFLINE_DEADTIME;
                display_changed = TRUE;
            }
            break;

        case P7_OFFLINE_DEADTIME:
            All_Motors_Off();
            if (p7_timer >= P7_DEADTIME_TICKS)
            {
                p7_timer = STARTCOUNT;
                if (circle_direction == DIR_CW)
                {
                    Spin_Clockwise(P7_EXIT_TURN_SPEED_L, P7_EXIT_TURN_SPEED_R);
                }
                else
                {
                    Spin_Counterclockwise(P7_EXIT_TURN_SPEED_L, P7_EXIT_TURN_SPEED_R);
                }
                p7_state = P7_TURN_INTO_CENTER;
                display_changed = TRUE;
            }
            break;

        case P7_TURN_INTO_CENTER:
            if (p7_timer >= dynamic_exit_turn_ticks)
            {
                All_Motors_Off();
                p7_timer = STARTCOUNT;
                p7_state = P7_EXIT_DRIVE_DEADTIME;
            }
            break;

        case P7_EXIT_DRIVE_DEADTIME:
            All_Motors_Off();
            if (p7_timer >= P7_DEADTIME_TICKS)
            {
                p7_timer = STARTCOUNT;
                Move_Forward(P7_EXIT_DRIVE_SPEED_L, P7_EXIT_DRIVE_SPEED_R);
                p7_state = P7_DRIVE_INTO_CENTER;
                display_changed = TRUE;
            }
            break;

        case P7_DRIVE_INTO_CENTER:
            Move_Forward(P7_EXIT_DRIVE_SPEED_L, P7_EXIT_DRIVE_SPEED_R);
            if (p7_timer >= dynamic_exit_drive_ticks)
            {
                Stop_Project_7();
            }
            break;

        case P7_STOPPED:
        default:
            All_Motors_Off();
            p7_clock_running = FALSE;
            break;
    }
}
