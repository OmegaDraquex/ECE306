//==============================================================================
// File Name: motors.c
// Description: Motor PWM generation via Timer B3, H-Bridge shoot-through &
//              back-EMF reversal dead-time protection, 2x 18650 battery-
//              compensated kinematic time math engine, and autonomous state
//              machines for:
//              - Project 7: Black Line Circle Intercept, Smart Low-Current
//                           Deceleration, Alternating-Wheel Turn Alignment,
//                           Kinematic 2-Lap Circle Tracking, and Center Exit
//              - Project 6: Line Intercept and Alternating-Wheel Alignment
//              - Project 5: Timed Forward/Reverse/Spin Sequence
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

// Project 5 sequence control variables (Retained)
unsigned int p5_state = P5_IDLE;
unsigned int p5_timer = STARTCOUNT;

// Project 6 sequence control variables (Retained)
volatile unsigned char p6_state = P6_IDLE;
volatile unsigned int p6_timer = STARTCOUNT;
unsigned char line_first_detected = DETECTOR_NONE;

// Project 7 sequence control & kinematic time-tracking variables
volatile unsigned char p7_state = P7_IDLE;
volatile unsigned int p7_timer = STARTCOUNT;
volatile unsigned int circle_lap_ticks = STARTCOUNT;
unsigned long circle_progress_units = STARTCOUNT;
unsigned int measured_intercept_ticks = P7_EXIT_DRIVE_TICKS;
unsigned int align_forward_ticks = STARTCOUNT;
unsigned char circle_direction = DIR_CCW;
unsigned char last_line_side = DETECTOR_LEFT;

// Live battery-compensated time targets (recomputed from 2x 18650 voltage)
unsigned int dynamic_net_volt          = P7_REF_NET_VOLT;
unsigned int dynamic_intercept_decel   = P7_INTERCEPT_DECEL_TICKS;
unsigned int dynamic_turn_init_max     = P7_TURN_INIT_MAX_TICKS;
unsigned int dynamic_step_timeout      = P7_STEP_TIMEOUT_TICKS;
unsigned int dynamic_exit_turn_ticks   = P7_EXIT_TURN_TICKS;
unsigned int dynamic_exit_drive_ticks  = P7_EXIT_DRIVE_TICKS;

// Low-level H-Bridge polarity & dead-time state tracking
static unsigned char left_bridge_dir       = MOTOR_DIR_OFF;
static unsigned char right_bridge_dir      = MOTOR_DIR_OFF;
static unsigned int  left_deadtime_start   = STARTCOUNT;
static unsigned int  right_deadtime_start  = STARTCOUNT;
static unsigned char left_in_deadtime      = FALSE;
static unsigned char right_in_deadtime     = FALSE;

//------------------------------------------------------------------------------
// Function: Update_Project7_Time_Math
// Description: Computes voltage-compensated maneuver durations from the live
//              2x 18650 battery voltage (bat_voltage_hundredths).
//              Because PWM is strictly 100% (minus straight-line motor trim),
//              chassis linear and angular velocity scale with net armature
//              voltage above the brush/gearbox stiction deadzone:
//                v(V_bat) ~ (V_bat - V_deadzone)
//                T(V_bat) = T_ref * (V_ref - V_deadzone) / (V_bat - V_deadzone)
//              Also refines the center-exit drive duration using the measured
//              center-to-edge intercept travel time.
// Inputs: None
// Outputs: None
// Globals: bat_voltage_hundredths, measured_intercept_ticks, dynamic_net_volt,
//          dynamic_intercept_decel, dynamic_turn_init_max,
//          dynamic_step_timeout, dynamic_exit_turn_ticks,
//          dynamic_exit_drive_ticks
//------------------------------------------------------------------------------
void Update_Project7_Time_Math(void)
{
    unsigned int clamped_bat = bat_voltage_hundredths;
    unsigned int scaled_exit_drive;

    // Fallback to nominal 7.60V if ADC has not yet completed its first sweep
    if (clamped_bat < P7_BAT_CLAMP_MIN)
    {
        clamped_bat = (clamped_bat == RESET_STATE) ? P7_REF_BAT_HUNDREDTHS : P7_BAT_CLAMP_MIN;
    }
    else if (clamped_bat > P7_BAT_CLAMP_MAX)
    {
        clamped_bat = P7_BAT_CLAMP_MAX;
    }

    dynamic_net_volt = clamped_bat - P7_MOTOR_DEADZONE_HUNDREDTHS;

    // Scale time durations inversely with net motor voltage
    dynamic_intercept_decel = (unsigned int)(((unsigned long)P7_INTERCEPT_DECEL_TICKS * P7_REF_NET_VOLT) / dynamic_net_volt);
    dynamic_turn_init_max   = (unsigned int)(((unsigned long)P7_TURN_INIT_MAX_TICKS   * P7_REF_NET_VOLT) / dynamic_net_volt);
    dynamic_step_timeout    = (unsigned int)(((unsigned long)P7_STEP_TIMEOUT_TICKS    * P7_REF_NET_VOLT) / dynamic_net_volt);
    dynamic_exit_turn_ticks = (unsigned int)(((unsigned long)P7_EXIT_TURN_TICKS       * P7_REF_NET_VOLT) / dynamic_net_volt);

    // Average the voltage-predicted center radius time with the actual measured
    // center-to-line intercept time, clamped to safe bounds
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
// Description: Configures Timer B3 Capture/Compare registers for 8 kHz PWM
//              motor control on Port 6 (P6.1, P6.2, P6.3, P6.4).
// Inputs: None
// Outputs: None
// Globals: P6SEL0, P6SEL1, P6DIR, TB3CCR0, TB3CCTL1..5, TB3CTL
//------------------------------------------------------------------------------
void Init_Motors_PWM(void)
{
    P6SEL0 |= (R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE);
    P6SEL1 &= ~(R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE);
    P6DIR  |= (R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE);

    TB3CCR0 = PWM_PERIOD - PWM_ONE_OFFSET;

    TB3CCTL1 = OUTMOD_7;
    TB3CCTL2 = OUTMOD_7; // LEFT_FORWARD_SPEED  (TB3CCR2)
    TB3CCTL3 = OUTMOD_7; // LEFT_REVERSE_SPEED  (TB3CCR3)
    TB3CCTL4 = OUTMOD_7; // RIGHT_FORWARD_SPEED (TB3CCR4)
    TB3CCTL5 = OUTMOD_7; // RIGHT_REVERSE_SPEED (TB3CCR5)

    All_Motors_Off();

    TB3CTL = TBSSEL__SMCLK | MC__UP | TBCLR;
}

//------------------------------------------------------------------------------
// Function: All_Motors_Off
// Description: Immediately sets all four H-Bridge PWM duty cycles to zero and
//              records the transition so any subsequent polarity reversal
//              respects the mandatory dead-time window.
// Inputs: None
// Outputs: None
// Globals: RIGHT_FORWARD_SPEED, RIGHT_REVERSE_SPEED,
//          LEFT_FORWARD_SPEED, LEFT_REVERSE_SPEED
//------------------------------------------------------------------------------
void All_Motors_Off(void)
{
    RIGHT_FORWARD_SPEED = WHEEL_OFF;
    RIGHT_REVERSE_SPEED = WHEEL_OFF;
    LEFT_FORWARD_SPEED  = WHEEL_OFF;
    LEFT_REVERSE_SPEED  = WHEEL_OFF;
}

//------------------------------------------------------------------------------
// Low-Level Motor Drive Primitives with Automatic Reversal Dead-Time Protection
// Prevents FET shoot-through and dangerous back-EMF plug-braking current surges
// whenever a motor is commanded from Forward -> Reverse or Reverse -> Forward.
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
// High-Level Chassis Motion Primitives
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
// Description: Verifies that forward and reverse PWM signals are never active
//              simultaneously on either H-Bridge, preventing FET shoot-through.
// Inputs: None
// Outputs: None
// Globals: P6IN, P1OUT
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
// PROJECT 7: Autonomous Black Line Circle Navigation (2 Laps + Center Exit)
//==============================================================================

//------------------------------------------------------------------------------
// Function: Start_Project_7
// Description: Initializes the Project 7 autonomous sequence when SW1 is
//              pressed. Turns on the IR Emitter, resets the 0.2s display
//              clock to 000.0s, computes initial 2x 18650 voltage-compensated
//              time targets, and enters P7_WAITING_START.
// Inputs: None
// Outputs: None
// Globals: p7_timer, circle_lap_ticks, circle_progress_units,
//          measured_intercept_ticks, align_forward_ticks, p7_time_tenths,
//          p7_clock_running, p7_state, event, line_first_detected,
//          display_changed
//------------------------------------------------------------------------------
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

//------------------------------------------------------------------------------
// Function: Stop_Project_7
// Description: Halts all motors, steps DAC down to idle voltage, turns off the
//              IR Emitter to conserve battery, freezes the 0.2-second display
//              timer, and transitions to the P7_STOPPED state.
// Inputs: None
// Outputs: None
// Globals: p7_clock_running, p7_state, P1OUT, display_changed
//------------------------------------------------------------------------------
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

//------------------------------------------------------------------------------
// Function: Run_Project_7
// Description: Executes the Project 7 autonomous state machine on the 5ms
//              Timer B0 timebase with live 2x 18650 voltage time-scaling,
//              PWM strictly for straight-line motor trim, and multi-stage
//              back-current-safe braking:
//              1. P7_WAITING_START:  1.0s startup delay ("Waiting").
//              2. P7_INTERCEPTING:   Drives forward from circle center with
//                                    early DAC downshift on gray/time lookahead
//                                    until either detector hits black ("Intercept").
//              3. P7_BRAKE_PULSE:    25ms all-FETs-OFF coast dead-time with
//                                    DAC at minimum (~2.0V), followed by a
//                                    20ms low-voltage check ONLY if momentum
//                                    carried the sensors off the black tape.
//              4. P7_WAIT_AT_LINE:   Pauses 1.5s on the line ("Waiting").
//              5. P7_TURNING_INIT & P7_STEP_OUTER/INNER_WHEEL:
//                                    Turns tangent to the circle and runs
//                                    Project 6's alternating-wheel alignment
//                                    while tracking forward arc progress.
//              6. P7_CIRCLING:       Follows the 36-inch black line circle for
//                                    two full laps using kinematic arc-length
//                                    progress integration ("Circling").
//              7. P7_OFFLINE_DEADTIME -> P7_TURN_INTO_CENTER ->
//                 P7_EXIT_DRIVE_DEADTIME -> P7_DRIVE_INTO_CENTER:
//                                    Turns 90 degrees inward and drives to the
//                                    circle center using voltage & intercept
//                                    calibrated timing ("Turning").
//              8. P7_STOPPED:        Stops motors, turns off IR Emitter, and
//                                    freezes the 0.2s display clock ("Stopped").
//------------------------------------------------------------------------------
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

    // Execute only when at least one 5 ms tick has elapsed
    if (elapsed_ticks == RESET_STATE)
    {
        return;
    }
    last_ticks = current_ticks;
    p7_timer  += elapsed_ticks;

    // Continuously update voltage-compensated time targets from 2x 18650 ADC
    Update_Project7_Time_Math();

    switch (p7_state)
    {
        case P7_IDLE:
            All_Motors_Off();
            break;

        //----------------------------------------------------------------------
        // State 1: 5.0-Second Initial Delay ("Waiting")
        //----------------------------------------------------------------------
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

        //----------------------------------------------------------------------
        // State 2: Drive Forward Until Black Line Intercept ("Intercept")
        //----------------------------------------------------------------------
        case P7_INTERCEPTING:
            Move_Forward(P7_INTERCEPT_SPEED_L, P7_INTERCEPT_SPEED_R);

            // Ignore initial motor startup transient for 100 ms
            if (p7_timer >= P7_INTERCEPT_BLIND_TICKS)
            {
                // Smart Pre-Braking: Step down DAC voltage in one step as soon
                // as either detector enters the gray approach zone OR once the
                // car reaches the predicted deceleration window. Zero back-EMF!
                if ((p7_timer >= dynamic_intercept_decel) ||
                    (ADC_Left_Det >= thresh_gray_left) ||
                    (ADC_Right_Det >= thresh_gray_right))
                {
                    Set_DAC_Target(DAC_CREEP_VALUE);
                }

                if ((ADC_Left_Det >= thresh_black_left) &&
                    (line_first_detected == DETECTOR_NONE))
                {
                    line_first_detected = DETECTOR_LEFT;
                }
                else if ((ADC_Right_Det >= thresh_black_right) &&
                         (line_first_detected == DETECTOR_NONE))
                {
                    line_first_detected = DETECTOR_RIGHT;
                }

                // Trigger stop sequence as soon as either detector hits Black
                if ((ADC_Left_Det >= thresh_black_left) ||
                    (ADC_Right_Det >= thresh_black_right))
                {
                    if (line_first_detected == DETECTOR_NONE)
                    {
                        line_first_detected = (ADC_Left_Det >= ADC_Right_Det)
                                              ? DETECTOR_LEFT : DETECTOR_RIGHT;
                    }

                    // Set travel direction based on approach angle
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

                    // Record actual center-to-circle travel ticks for exit math
                    measured_intercept_ticks = p7_timer;
                    Update_Project7_Time_Math();

                    // Phase 1 of Smart Stop: Turn all FETs OFF and drop DAC to
                    // minimum (~2.0V) for 25ms dead-time before any check pulse
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    p7_timer = STARTCOUNT;
                    p7_state = P7_BRAKE_PULSE;
                }
            }
            break;

        //----------------------------------------------------------------------
        // State 3: Smart Back-Current-Safe Stop Verification
        //   - First 25ms (P7_DEADTIME_TICKS): All FETs OFF, DAC dropped to ~2V
        //     so motor inductance and back-EMF decay safely.
        //   - After 25ms: If either detector is still on the black tape, skip
        //     reverse braking completely! Only if momentum carried both sensors
        //     off the tape, apply a 20ms low-voltage check pulse.
        //----------------------------------------------------------------------
        case P7_BRAKE_PULSE:
            if (p7_timer < P7_DEADTIME_TICKS)
            {
                All_Motors_Off();
            }
            else if ((ADC_Left_Det >= thresh_black_left) ||
                     (ADC_Right_Det >= thresh_black_right) ||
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
                // Safe post-deadtime micro-check at minimum DAC voltage
                Move_Reverse(P7_BRAKE_SPEED_L, P7_BRAKE_SPEED_R);
            }
            break;

        //----------------------------------------------------------------------
        // State 4: Pause on Black Line for TA Verification ("Waiting")
        //----------------------------------------------------------------------
        case P7_WAIT_AT_LINE:
            All_Motors_Off();
            if (p7_timer >= P7_LINE_PAUSE_TICKS)
            {
                p7_timer = STARTCOUNT;
                walk_cycle = STARTCOUNT;

                // Begin initial spin to align chassis tangent to the circle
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

        //----------------------------------------------------------------------
        // State 5: Initial Turn Onto Tangent of Circle ("Turning")
        //----------------------------------------------------------------------
        case P7_TURNING_INIT:
            if (p7_timer >= P7_TURN_INIT_MIN_TICKS)
            {
                unsigned char aligned_sensor_black = (circle_direction == DIR_CW)
                    ? (ADC_Right_Det >= thresh_black_right)
                    : (ADC_Left_Det >= thresh_black_left);

                if (aligned_sensor_black || (p7_timer >= dynamic_turn_init_max))
                {
                    All_Motors_Off();
                    p7_timer = STARTCOUNT;
                    walk_cycle = STARTCOUNT;

                    // Transition into Project 6's alternating-wheel alignment.
                    // Note: The outer wheel was already moving forward during
                    // the spin, and the inner wheel is set to WHEEL_OFF, so no
                    // motor reverses polarity here.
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

        //----------------------------------------------------------------------
        // State 6: Project 6 Alternating-Wheel Outer Step ("Turning")
        //----------------------------------------------------------------------
        case P7_STEP_OUTER_WHEEL:
        {
            unsigned char outer_sees_white = (circle_direction == DIR_CW)
                ? (ADC_Left_Det < thresh_black_left)
                : (ADC_Right_Det < thresh_black_right);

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

        //----------------------------------------------------------------------
        // State 7: Project 6 Alternating-Wheel Inner Step ("Turning")
        //----------------------------------------------------------------------
        case P7_STEP_INNER_WHEEL:
        {
            unsigned char inner_sees_black = (circle_direction == DIR_CW)
                ? (ADC_Right_Det >= thresh_black_right)
                : (ADC_Left_Det >= thresh_black_left);

            align_forward_ticks += elapsed_ticks;

            if ((inner_sees_black && (p7_timer >= P7_STEP_MIN_TICKS)) ||
                (p7_timer >= dynamic_step_timeout))
            {
                All_Motors_Off();
                p7_timer = STARTCOUNT;
                walk_cycle++;

                unsigned char both_black = (ADC_Left_Det >= thresh_black_left) &&
                                           (ADC_Right_Det >= thresh_black_right);

                if (both_black || (walk_cycle >= P7_MAX_WALK_CYCLES))
                {
                    // Credit forward perimeter progress made during single-wheel
                    // alignment steps (0.5 * v0 -> align_forward_ticks / 2)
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

        //----------------------------------------------------------------------
        // State 8: Follow Black Line Around Circle Twice ("Circling")
        //   Uses pure matched PWM (100% minus straight trim, or OFF) and
        //   kinematic arc-length integration scaled by live 2x 18650 voltage.
        //----------------------------------------------------------------------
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
                    // Time-sliced gentle left curve without PWM speed chopping:
                    // alternate full straight tick and single-wheel pivot tick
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
                    // Time-sliced gentle right curve without PWM speed chopping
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
                    //Spinning in place or in deadtime makes zero forward lap progress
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

            // Integrate voltage-scaled kinematic arc progress along the circle:
            //   delta_units = elapsed_ticks * tick_weight * (net_volt / ref_net_volt)
            if (tick_weight > PROGRESS_WEIGHT_STOPPED)
            {
                scaled_progress_delta = ((unsigned long)elapsed_ticks * tick_weight * dynamic_net_volt) / P7_REF_NET_VOLT;
                circle_progress_units += scaled_progress_delta;
                circle_lap_ticks = (unsigned int)(circle_progress_units >> SHIFT_DIV_4);
            }

            // Check if 2 full kinematic laps around the circle have completed
            if (circle_progress_units >= P7_TWO_LAPS_UNITS)
            {
                All_Motors_Off();
                p7_timer = STARTCOUNT;
                p7_state = P7_OFFLINE_DEADTIME;
                display_changed = TRUE;
            }
            break;

        //----------------------------------------------------------------------
        // State 12: 25ms Dead-Time Before 90-Degree Center Turn
        //----------------------------------------------------------------------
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

        //----------------------------------------------------------------------
        // State 9: Turn 90 Degrees Into Circle Center ("Turning")
        //----------------------------------------------------------------------
        case P7_TURN_INTO_CENTER:
            if (p7_timer >= dynamic_exit_turn_ticks)
            {
                All_Motors_Off();
                p7_timer = STARTCOUNT;
                p7_state = P7_EXIT_DRIVE_DEADTIME;
            }
            break;

        //----------------------------------------------------------------------
        // State 13: 25ms Dead-Time Between Inward Spin and Center Forward Drive
        //           (Prevents slamming the inside wheel from Reverse to Forward)
        //----------------------------------------------------------------------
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

        //----------------------------------------------------------------------
        // State 10: Drive Forward Into Circle Center ("Turning")
        //----------------------------------------------------------------------
        case P7_DRIVE_INTO_CENTER:
            Move_Forward(P7_EXIT_DRIVE_SPEED_L, P7_EXIT_DRIVE_SPEED_R);
            if (p7_timer >= dynamic_exit_drive_ticks)
            {
                // Completed 2 laps and parked in center: stop motors & clock
                Stop_Project_7();
            }
            break;

        //----------------------------------------------------------------------
        // State 11: Stopped in Circle Center ("Stopped")
        //----------------------------------------------------------------------
        case P7_STOPPED:
        default:
            All_Motors_Off();
            p7_clock_running = FALSE;
            break;
    }
}

//==============================================================================
// PROJECT 6: Autonomous Circle Intercept & Alignment (Retained from Project 6)
//==============================================================================

void Start_Project_6(void)
{
    All_Motors_Off();
    Emitter_On();
    p6_timer = STARTCOUNT;
    p6_state = P6_START_DELAY;
    event = PROJECT6_RUN;
    line_first_detected = DETECTOR_NONE;
    display_changed = TRUE;
}

void Run_Project_6(void)
{
    static unsigned int last_ticks = STARTCOUNT;
    unsigned int current_ticks = time_ticks_5ms;
    unsigned int elapsed_ticks = current_ticks - last_ticks;
    static unsigned char walk_cycle = STARTCOUNT;

    if (elapsed_ticks == RESET_STATE)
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
            All_Motors_Off();
            if (p6_timer >= TIME_1_SEC)
            {
                p6_timer = STARTCOUNT;
                walk_cycle = STARTCOUNT;
                line_first_detected = DETECTOR_NONE;
                Move_Forward(P6_SEARCH_SPEED_LEFT, P6_SEARCH_SPEED_RIGHT);
                p6_state = P6_SEARCH_LINE;
            }
            break;

        case P6_SEARCH_LINE:
            Move_Forward(P6_SEARCH_SPEED_LEFT, P6_SEARCH_SPEED_RIGHT);
            if ((ADC_Left_Det >= thresh_black_left) && (line_first_detected == DETECTOR_NONE))
            {
                line_first_detected = DETECTOR_LEFT;
            }
            else if ((ADC_Right_Det >= thresh_black_right) && (line_first_detected == DETECTOR_NONE))
            {
                line_first_detected = DETECTOR_RIGHT;
            }

            if ((ADC_Left_Det >= thresh_black_left) || (ADC_Right_Det >= thresh_black_right))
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

        case P6_LINE_DETECTED_STOP:
            All_Motors_Off();
            if (p6_timer >= TIME_3_5_SEC)
            {
                p6_timer = STARTCOUNT;
                walk_cycle = STARTCOUNT;
                if (line_first_detected == DETECTOR_RIGHT)
                {
                    Set_Left_Motor_Forward(P6_STEP_SPEED_LEFT);
                    Set_Right_Motor_Forward(WHEEL_OFF);
                }
                else
                {
                    Set_Right_Motor_Forward(P6_STEP_SPEED_RIGHT);
                    Set_Left_Motor_Forward(WHEEL_OFF);
                }
                p6_state = P6_STEP_OUTER_WHEEL;
            }
            break;

        case P6_STEP_OUTER_WHEEL:
        {
            unsigned char outer_sees_white = (line_first_detected == DETECTOR_RIGHT)
                ? (ADC_Left_Det < thresh_black_left)
                : (ADC_Right_Det < thresh_black_right);

            if ((outer_sees_white && (p6_timer >= P6_STEP_MIN_TICKS)) || (p6_timer >= P6_STEP_TIMEOUT_TICKS))
            {
                All_Motors_Off();
                p6_timer = STARTCOUNT;
                if (line_first_detected == DETECTOR_RIGHT)
                {
                    Set_Right_Motor_Forward(P6_STEP_SPEED_RIGHT);
                    Set_Left_Motor_Forward(WHEEL_OFF);
                }
                else
                {
                    Set_Left_Motor_Forward(P6_STEP_SPEED_LEFT);
                    Set_Right_Motor_Forward(WHEEL_OFF);
                }
                p6_state = P6_STEP_INNER_WHEEL;
            }
        }
        break;

        case P6_STEP_INNER_WHEEL:
        {
            unsigned char inner_sees_black = (line_first_detected == DETECTOR_RIGHT)
                ? (ADC_Right_Det >= thresh_black_right)
                : (ADC_Left_Det >= thresh_black_left);

            if ((inner_sees_black && (p6_timer >= P6_STEP_MIN_TICKS)) || (p6_timer >= P6_STEP_TIMEOUT_TICKS))
            {
                All_Motors_Off();
                p6_timer = STARTCOUNT;
                walk_cycle++;
                unsigned char both_black = (ADC_Left_Det >= thresh_black_left) &&
                                           (ADC_Right_Det >= thresh_black_right);

                if (both_black || (walk_cycle >= P6_MAX_WALK_CYCLES))
                {
                    p6_state = P6_LINE_ALIGNED;
                }
                else
                {
                    if (line_first_detected == DETECTOR_RIGHT)
                    {
                        Set_Left_Motor_Forward(P6_STEP_SPEED_LEFT);
                        Set_Right_Motor_Forward(WHEEL_OFF);
                    }
                    else
                    {
                        Set_Right_Motor_Forward(P6_STEP_SPEED_RIGHT);
                        Set_Left_Motor_Forward(WHEEL_OFF);
                    }
                    p6_state = P6_STEP_OUTER_WHEEL;
                }
            }
        }
        break;

        case P6_LINE_ALIGNED:
        default:
            All_Motors_Off();
            break;
    }
}

//==============================================================================
// PROJECT 5: Timed Movement Sequence (Retained for Backwards Compatibility)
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

    if (elapsed_ticks == RESET_STATE)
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
