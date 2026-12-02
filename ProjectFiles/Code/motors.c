//==============================================================================
// File Name: motors.c
// Description: Motor PWM generation via Timer B3, H-Bridge shoot-through &
//              back-EMF reversal dead-time protection, and Project 10
//              autonomous black-line intercept, 12s-paused stage progression,
//              5-state IR line following, IMU circle lap tracking, and outward
//              circle exit navigation.
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "Include/macros.h"
#include "msp430.h"
#include "Include/functions.h"
#include "Include/ports.h"
#include "Include/sensor.h"
#include "Include/bno055.h"
#include "Include/optical_flow.h"
#include "Include/calibration.h"
#include "Include/serial.h"
#include "Include/project10.h"
#include <string.h>

extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern volatile unsigned char display_changed;
extern volatile unsigned int time_ticks_5ms;
extern volatile char event;

// Project 10 autonomous black-line state machine & helper constants
#define P10_FLOW_LEVER_MUL      (1072UL)
#define P10_FLOW_LEVER_SHIFT    (13U)
#define P10_FLOW_CPC_MIN        (10U)
#define P10_GENTLE_MOD_MASK     (0x01U)
#define P10_TURN_FALLBACK_TICKS (150U)

static P10_BL_State_t bl_state            = BL_STATE_IDLE;
static unsigned int   bl_state_ticks      = RESET_STATE;
static unsigned int   bl_offline_ticks    = RESET_STATE;
static unsigned int   bl_travel_ticks     = RESET_STATE;
static unsigned int   bl_imu_div          = RESET_STATE;
static unsigned int   bl_flow_div         = RESET_STATE;
static unsigned char  bl_accessed_i2c     = FALSE;
static unsigned char  bl_cfg_line_dir     = P10_BL_LINE_DIR_AUTO;
static unsigned char  bl_pad8_track       = FALSE;
static unsigned char  bl_blank_cm         = P10_BL_BLANK_PAD8_CM;
static unsigned char  bl_white_ticks      = RESET_STATE;
static unsigned char  bl_black_ticks      = RESET_STATE;
static unsigned char  bl_white_board_seen = FALSE;
static unsigned char  bl_first_hit        = DETECTOR_NONE;
static unsigned char  bl_first_gray       = DETECTOR_NONE;
static unsigned char  bl_circle_dir       = DIR_CCW;
static unsigned char  bl_last_line_side   = DETECTOR_LEFT;
static unsigned char  bl_was_offline      = FALSE;
static unsigned char  bl_gentle_toggle    = RESET_STATE;
static unsigned char  bl_lap_count        = RESET_STATE;
static unsigned char  bl_recover_count    = RESET_STATE;
static unsigned char  bl_exit_override    = P10_BL_EXIT_AUTO;
static unsigned char  bl_fallback_cw      = TRUE;
static int            bl_cached_hdg       = RESET_STATE;
static int            bl_cached_yaw       = RESET_STATE;
static int            bl_drive_hdg        = RESET_STATE;
static int            bl_turn_start_hdg   = RESET_STATE;
static int            bl_prev_hdg         = RESET_STATE;
static int            bl_flow_prev_hdg    = -1;
static int            bl_monotone_deg     = RESET_STATE;
static unsigned int   bl_reverse_deg      = RESET_STATE;
static int            bl_circle_accum_deg = RESET_STATE;
static long           bl_flow_counts      = 0L;
static Cal_Turn_Session_t bl_turn_sess;

// Low-level H-Bridge polarity & dead-time state tracking
unsigned char left_bridge_dir       = MOTOR_DIR_OFF;
unsigned char right_bridge_dir      = MOTOR_DIR_OFF;
static unsigned int  left_deadtime_start   = STARTCOUNT;
static unsigned int  right_deadtime_start  = STARTCOUNT;
static unsigned char left_in_deadtime      = FALSE;
static unsigned char right_in_deadtime     = FALSE;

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
// PROJECT 10: Autonomous Black-Line Intercept, Follow, Circle & Exit
//==============================================================================

//------------------------------------------------------------------------------
// Function: P10_Reset_Runtime_Vars
// Description: Clears all Project 10 autonomous state machine counters & flags.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
static void P10_Reset_Runtime_Vars(void)
{
    bl_state_ticks      = RESET_STATE;
    bl_offline_ticks    = RESET_STATE;
    bl_travel_ticks     = RESET_STATE;
    bl_imu_div          = RESET_STATE;
    bl_flow_div         = RESET_STATE;
    bl_accessed_i2c     = FALSE;
    bl_white_ticks      = RESET_STATE;
    bl_black_ticks      = RESET_STATE;
    bl_white_board_seen = FALSE;
    bl_first_hit        = DETECTOR_NONE;
    bl_first_gray       = DETECTOR_NONE;
    bl_was_offline      = FALSE;
    bl_gentle_toggle    = RESET_STATE;
    bl_lap_count        = RESET_STATE;
    bl_recover_count    = RESET_STATE;
    bl_exit_override    = P10_BL_EXIT_AUTO;
    bl_monotone_deg     = RESET_STATE;
    bl_reverse_deg      = RESET_STATE;
    bl_circle_accum_deg = RESET_STATE;
    bl_flow_counts      = 0L;
    bl_flow_prev_hdg    = -1;
}

//------------------------------------------------------------------------------
// Function: P10_Refresh_IMU_Now
// Description: Refreshes cached BNO055 heading/yaw once when exiting stationary
//              pauses so braking skid does not bias subsequent turn tracking.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
static void P10_Refresh_IMU_Now(void)
{
    int h = 0;
    int yr = 0;
    if (bno055_present && BNO055_Read_Motion_Telemetry(&h, &yr))
    {
        bl_cached_hdg = h;
        bl_cached_yaw = yr;
        bl_accessed_i2c = TRUE;
    }
}

//------------------------------------------------------------------------------
// Function: P10_Reset_Flow_Leg
// Description: Drains any pending XIAO SAMD21 optical flow deltas over I2C and
//              zeros cumulative linear leg distance & heading reference.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
static void P10_Reset_Flow_Leg(void)
{
    if (flow_sensor_present)
    {
        Flow_Update_Odometry();
        Flow_Reset_Origin();
        bl_accessed_i2c = TRUE;
    }
    bl_flow_counts   = 0L;
    bl_flow_prev_hdg = bl_cached_hdg;
    bl_flow_div      = RESET_STATE;
}

//------------------------------------------------------------------------------
// Function: P10_Accumulate_Linear_Flow
// Description: Integrates forward optical flow distance with lever-arm removal.
// Inputs: elapsed_ticks - 5ms ticks since previous call
// Outputs: None (updates bl_flow_counts, bl_accessed_i2c)
//------------------------------------------------------------------------------
static void P10_Accumulate_Linear_Flow(unsigned int elapsed_ticks)
{
    long cpc;
    int d_hdg = 0;
    long rot_bias = 0L;
    long net_dy;

    if (!flow_sensor_present)
    {
        return;
    }
    bl_flow_div += elapsed_ticks;
    if (bl_flow_div < P10_BL_FLOW_POLL_TICKS)
    {
        return;
    }
    bl_flow_div = RESET_STATE;
    Flow_Update_Odometry();
    bl_accessed_i2c = TRUE;

    cpc = (car_cal.flow_counts_per_cm >= P10_FLOW_CPC_MIN)
          ? (long)car_cal.flow_counts_per_cm : (long)DEFAULT_FLOW_COUNTS_PER_CM;
    if (bl_flow_prev_hdg < 0)
    {
        bl_flow_prev_hdg = bl_cached_hdg;
    }
    d_hdg = PID_Compute_Heading_Error(bl_cached_hdg, bl_flow_prev_hdg);
    bl_flow_prev_hdg = bl_cached_hdg;

    if (d_hdg != 0)
    {
        unsigned int abs_d = (unsigned int)((d_hdg < 0) ? -d_hdg : d_hdg);
        unsigned long abs_rot = (((unsigned long)abs_d * (unsigned long)cpc * P10_FLOW_LEVER_MUL) >> P10_FLOW_LEVER_SHIFT);
        rot_bias = (d_hdg > 0) ? (long)abs_rot : -(long)abs_rot;
    }
    net_dy = (long)flow_delta_y - rot_bias;
    bl_flow_counts += (net_dy >= 0L) ? net_dy : -net_dy;
}

//------------------------------------------------------------------------------
// Function: P10_Step_Line_Follow
// Description: Closed-loop 5-state IR black-line tracker using Vmin-anchored
//              SLOW DAC and calibrated steering trim + CRAWL offline spin.
// Inputs: elapsed_ticks - 5ms ticks since previous step
// Outputs: None
//------------------------------------------------------------------------------
static void P10_Step_Line_Follow(unsigned int elapsed_ticks)
{
    unsigned char line_pos = Evaluate_Line_Position();
    unsigned char pad8_travel_guard = (bl_state == BL_STATE_TRAVEL && bl_pad8_track &&
                                       bl_cfg_line_dir == P10_BL_LINE_DIR_CW && bno055_present)
                                      ? TRUE : FALSE;
    int rel_hdg = pad8_travel_guard ? PID_Compute_Heading_Error(bl_cached_hdg, bl_drive_hdg) : 0;
    unsigned int tl = RESET_STATE;
    unsigned int tr = RESET_STATE;
    unsigned int pl;
    unsigned int pr;

    bl_gentle_toggle = (unsigned char)((bl_gentle_toggle + ONE_TIME_VAL) & P10_GENTLE_MOD_MASK);
    Cal_Get_Tier_Trim(SPEED_TIER_SLOW, &tl, &tr);
    pl = (PWM_FULL > tl) ? (PWM_FULL - tl) : PWM_FULL;
    pr = (PWM_FULL > tr) ? (PWM_FULL - tr) : PWM_FULL;

    switch (line_pos)
    {
        case LINE_CENTER:
            bl_was_offline = FALSE;
            Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_SLOW));
            if (pad8_travel_guard && rel_hdg >= P10_BL_PAD8_BIAS_DEG)
            {
                bl_last_line_side = DETECTOR_LEFT;
                if (bl_gentle_toggle == RESET_STATE) Move_Forward(pl, pr);
                else                                 Move_Forward(WHEEL_OFF, pr);
            }
            else
            {
                Move_Forward(pl, pr);
            }
            break;

        case LINE_LEFT:
            bl_was_offline = FALSE;
            bl_last_line_side = DETECTOR_LEFT;
            Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_SLOW));
            Move_Forward(WHEEL_OFF, pr);
            break;

        case LINE_RIGHT:
            bl_was_offline = FALSE;
            bl_last_line_side = DETECTOR_RIGHT;
            Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_SLOW));
            Move_Forward(pl, WHEEL_OFF);
            break;

        case LINE_GRAY_LEFT:
            bl_was_offline = FALSE;
            bl_last_line_side = DETECTOR_LEFT;
            Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_SLOW));
            if (bl_gentle_toggle == RESET_STATE) Move_Forward(pl, pr);
            else                                 Move_Forward(WHEEL_OFF, pr);
            break;

        case LINE_GRAY_RIGHT:
            bl_was_offline = FALSE;
            bl_last_line_side = DETECTOR_RIGHT;
            Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_SLOW));
            if (pad8_travel_guard && rel_hdg >= P10_BL_PAD8_RIGHT_GUARD_DEG)
            {
                Move_Forward(pl, pr);
            }
            else if (bl_gentle_toggle == RESET_STATE)
            {
                Move_Forward(pl, pr);
            }
            else
            {
                Move_Forward(pl, WHEEL_OFF);
            }
            break;

        case LINE_NONE:
        default:
            if (!bl_was_offline)
            {
                bl_was_offline = TRUE;
                bl_offline_ticks = RESET_STATE;
                All_Motors_Off();
            }
            else if (bl_offline_ticks < P7_DEADTIME_TICKS)
            {
                bl_offline_ticks += elapsed_ticks;
                All_Motors_Off();
            }
            else
            {
                Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_CRAWL));
                if ((bl_last_line_side == DETECTOR_LEFT) ||
                    (pad8_travel_guard && rel_hdg >= P10_BL_PAD8_OFFLINE_LEFT_DEG))
                {
                    Spin_Counterclockwise(pl, pr);
                }
                else
                {
                    Spin_Clockwise(pl, pr);
                }
            }
            break;
    }
}

//------------------------------------------------------------------------------
// Function: P10_BL_Init
// Description: Initializes the Project 10 autonomous black-line engine.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
void P10_BL_Init(void)
{
    P10_Reset_Runtime_Vars();
    bl_cfg_line_dir  = P10_BL_LINE_DIR_AUTO;
    bl_pad8_track    = FALSE;
    bl_blank_cm      = P10_BL_BLANK_PAD8_CM;
    bl_circle_dir    = DIR_CCW;
    bl_last_line_side = DETECTOR_LEFT;
    bl_state         = BL_STATE_IDLE;
}

//------------------------------------------------------------------------------
// Function: P10_BL_Start
// Description: Begins autonomous black-line intercept from Pad 8 or Lab start.
// Inputs: aim_turn_deg  - Signed IMU aim turn (-90..+90 deg before driving)
//         line_turn_dir - P10_BL_LINE_DIR_AUTO / _CW / _CCW
//         blank_cm      - Initial Pad-8 distance blanking in cm (0, 35, or 50)
// Outputs: None
//------------------------------------------------------------------------------
void P10_BL_Start(int aim_turn_deg, unsigned char line_turn_dir, unsigned char blank_cm)
{
    int h = 0;
    int yr = 0;

    if (aim_turn_deg > P10_BL_MAX_AIM_DEG)  aim_turn_deg = P10_BL_MAX_AIM_DEG;
    if (aim_turn_deg < -P10_BL_MAX_AIM_DEG) aim_turn_deg = -P10_BL_MAX_AIM_DEG;

    All_Motors_Off();
    Set_DAC_Target(DAC_BRAKE_VALUE);
    P10_Reset_Runtime_Vars();
    bl_pad8_track   = (blank_cm != P10_BL_BLANK_LAB_CM) ? TRUE : FALSE;
    if (bl_pad8_track && line_turn_dir == P10_BL_LINE_DIR_AUTO)
    {
        line_turn_dir = P10_BL_LINE_DIR_CW;
    }
    bl_cfg_line_dir = line_turn_dir;
    bl_blank_cm     = blank_cm;
    bl_circle_dir   = (line_turn_dir == P10_BL_LINE_DIR_CW) ? DIR_CW : DIR_CCW;
    bl_last_line_side = (bl_circle_dir == DIR_CW) ? DETECTOR_RIGHT : DETECTOR_LEFT;
    Emitter_On();

    if (bno055_present && BNO055_Read_Motion_Telemetry(&h, &yr))
    {
        bl_cached_hdg = h;
        bl_cached_yaw = yr;
        bl_accessed_i2c = TRUE;
    }
    P10_Reset_Flow_Leg();

    if (aim_turn_deg != 0)
    {
        bl_fallback_cw = (aim_turn_deg > 0) ? TRUE : FALSE;
        if (bno055_present)
        {
            Cal_Turn_Start_Tier(&bl_turn_sess, bl_cached_hdg, aim_turn_deg,
                                FALSE, P10_BL_TURN_TIMEOUT_TICKS, SPEED_TIER_MED);
            Cal_Turn_Step(&bl_turn_sess, bl_cached_hdg, bl_cached_yaw, 0U);
        }
        bl_state = BL_STATE_AIM_TURN;
    }
    else
    {
        bl_drive_hdg = bl_cached_hdg;
        Cal_Reset_Straight_PID(bl_drive_hdg);
        bl_state = BL_STATE_APPROACH;
    }
    Display_Trigger_Backlight();
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: P10_BL_Request_Exit
// Description: Commands the single final outward exit turn & >2ft straight run.
// Inputs: exit_dir_override - P10_BL_EXIT_AUTO / _LEFT / _RIGHT
// Outputs: None
//------------------------------------------------------------------------------
void P10_BL_Request_Exit(unsigned char exit_dir_override)
{
    if (bl_state == BL_STATE_IDLE || bl_state == BL_STATE_DONE ||
        bl_state >= BL_STATE_EXIT_SETTLE)
    {
        return;
    }

    All_Motors_Off();
    Set_DAC_Target(DAC_BRAKE_VALUE);
    bl_exit_override = exit_dir_override;
    bl_state_ticks   = RESET_STATE;
    bl_state         = BL_STATE_EXIT_SETTLE;
    IoT_Request_Telemetry();
    Display_Trigger_Backlight();
    display_changed  = TRUE;
}

//------------------------------------------------------------------------------
// Function: P10_BL_Abort
// Description: Immediately stops all motors, cuts IR emitter, and idles BL FSM.
// Inputs: None
// Outputs: None
//------------------------------------------------------------------------------
void P10_BL_Abort(void)
{
    All_Motors_Off();
    Set_DAC_Target(DAC_BRAKE_VALUE);
    Emitter_Off();
    P10_Reset_Runtime_Vars();
    bl_state = BL_STATE_IDLE;
    display_changed = TRUE;
}

//------------------------------------------------------------------------------
// Function: P10_BL_Tick
// Description: Steps the Project 10 autonomous black-line navigation state
//              machine by elapsed_ticks (5ms units).
// Inputs: elapsed_ticks - 5ms ticks elapsed since previous foreground pass
// Outputs: None
//------------------------------------------------------------------------------
void P10_BL_Tick(unsigned int elapsed_ticks)
{
    unsigned int adc_l = RESET_STATE;
    unsigned int adc_r = RESET_STATE;

    if (elapsed_ticks == RESET_STATE || bl_state == BL_STATE_IDLE || bl_state == BL_STATE_DONE)
    {
        return;
    }

    bl_state_ticks += elapsed_ticks;

    // 100 Hz BNO055 IMU poll during active steering, circling, or turning
    if (bno055_present &&
        bl_state != BL_STATE_INTERCEPT_PAUSE &&
        bl_state != BL_STATE_TURN_PAUSE &&
        bl_state != BL_STATE_CIRCLE_PAUSE)
    {
        bl_imu_div += elapsed_ticks;
        if (bl_imu_div >= P10_BL_IMU_POLL_TICKS)
        {
            int h = 0;
            int yr = 0;
            bl_imu_div = RESET_STATE;
            bl_accessed_i2c = TRUE;
            if (BNO055_Read_Motion_Telemetry(&h, &yr))
            {
                bl_cached_hdg = h;
                bl_cached_yaw = yr;
            }
        }
    }

    switch (bl_state)
    {
        case BL_STATE_AIM_TURN:
            if (bno055_present)
            {
                if (!Cal_Turn_Step(&bl_turn_sess, bl_cached_hdg, bl_cached_yaw, elapsed_ticks))
                {
                    break;
                }
            }
            else if (bl_state_ticks < P10_TURN_FALLBACK_TICKS)
            {
                Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_MED));
                if (bl_fallback_cw) Spin_Clockwise(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);
                else                Spin_Counterclockwise(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);
                break;
            }
            All_Motors_Off();
            Set_DAC_Target(DAC_BRAKE_VALUE);
            bl_drive_hdg = bl_cached_hdg;
            Cal_Reset_Straight_PID(bl_drive_hdg);
            P10_Reset_Flow_Leg();
            bl_state_ticks   = RESET_STATE;
            bl_white_ticks   = RESET_STATE;
            bl_black_ticks   = RESET_STATE;
            bl_white_board_seen = FALSE;
            bl_first_gray       = DETECTOR_NONE;
            Emitter_On();
            bl_state = BL_STATE_APPROACH;
            display_changed = TRUE;
            break;

        case BL_STATE_APPROACH:
        {
            unsigned char blank_done = (bl_blank_cm == P10_BL_BLANK_LAB_CM) ? TRUE : FALSE;

            P10_Accumulate_Linear_Flow(elapsed_ticks);
            Cal_Drive_Straight_Locked(SPEED_TIER_SLOW, bl_drive_hdg,
                                      bl_cached_hdg, bl_cached_yaw, TRUE);

            if (!blank_done)
            {
                unsigned int fallback_ticks = (unsigned int)bl_blank_cm * P10_BL_BLANK_TICKS_PER_CM;
                if ((flow_sensor_present && bl_flow_counts >= Cal_Flow_Target_Cm((int)bl_blank_cm)) ||
                    (bl_state_ticks >= fallback_ticks))
                {
                    blank_done = TRUE;
                    bl_blank_cm = P10_BL_BLANK_LAB_CM;
                }
            }

            if (blank_done)
            {
                Get_Line_Sensors_Atomic(&adc_l, &adc_r);
                if (!bl_white_board_seen)
                {
                    if (adc_l < thresh_gray_left && adc_r < thresh_gray_right)
                    {
                        if (++bl_white_ticks >= P10_BL_WHITE_CONFIRM_TICKS)
                        {
                            bl_white_board_seen = TRUE;
                            bl_black_ticks = RESET_STATE;
                        }
                    }
                    else
                    {
                        bl_white_ticks = RESET_STATE;
                    }
                }
                else
                {
                    unsigned char l_black = (adc_l >= thresh_black_left) ? TRUE : FALSE;
                    unsigned char r_black = (adc_r >= thresh_black_right) ? TRUE : FALSE;
                    unsigned char l_gray  = (adc_l >= thresh_gray_left) ? TRUE : FALSE;
                    unsigned char r_gray  = (adc_r >= thresh_gray_right) ? TRUE : FALSE;

                    if (bl_first_gray == DETECTOR_NONE)
                    {
                        if (l_gray && !r_gray)      bl_first_gray = DETECTOR_LEFT;
                        else if (r_gray && !l_gray) bl_first_gray = DETECTOR_RIGHT;
                    }

                    if (l_black || r_black)
                    {
                        if (++bl_black_ticks >= P10_BL_BLACK_CONFIRM_TICKS)
                        {
                            if (l_black && !r_black)
                            {
                                bl_first_hit = DETECTOR_LEFT;
                            }
                            else if (r_black && !l_black)
                            {
                                bl_first_hit = DETECTOR_RIGHT;
                            }
                            else if (bl_first_gray != DETECTOR_NONE)
                            {
                                bl_first_hit = bl_first_gray;
                            }
                            else
                            {
                                unsigned int l_margin = adc_l - thresh_black_left;
                                unsigned int r_margin = adc_r - thresh_black_right;
                                bl_first_hit = (l_margin >= r_margin) ? DETECTOR_LEFT : DETECTOR_RIGHT;
                            }
                            All_Motors_Off();
                            Set_DAC_Target(DAC_BRAKE_VALUE);
                            bl_state_ticks = RESET_STATE;
                            bl_state = BL_STATE_INTERCEPT_BRAKE;
                            break;
                        }
                    }
                    else
                    {
                        bl_black_ticks = RESET_STATE;
                        if (!l_gray && !r_gray)
                        {
                            bl_first_gray = DETECTOR_NONE;
                        }
                    }
                }
            }

            if (bl_state_ticks >= P10_BL_APPROACH_TIMEOUT_TICKS)
            {
                P10_BL_Abort();
            }
            break;
        }

        case BL_STATE_INTERCEPT_BRAKE:
            if (bl_state_ticks < P7_DEADTIME_TICKS)
            {
                All_Motors_Off();
                break;
            }
            Get_Line_Sensors_Atomic(&adc_l, &adc_r);
            if (adc_l >= thresh_black_left || adc_r >= thresh_black_right ||
                bl_state_ticks >= (P7_DEADTIME_TICKS + P10_BL_SMART_BRAKE_MAX_TICKS))
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                bl_state_ticks = RESET_STATE;
                bl_state = BL_STATE_INTERCEPT_PAUSE;
                IoT_Request_Telemetry();
                Display_Trigger_Backlight();
                display_changed = TRUE;
            }
            else
            {
                Cal_Drive_Straight_OpenLoop(SPEED_TIER_CRAWL, FALSE);
            }
            break;

        case BL_STATE_INTERCEPT_PAUSE:
            All_Motors_Off();
            Set_DAC_Target(DAC_BRAKE_VALUE);
            if (bl_state_ticks >= P10_BL_PAUSE_TICKS)
            {
                if (bl_cfg_line_dir == P10_BL_LINE_DIR_CW)
                {
                    bl_circle_dir = DIR_CW;
                }
                else if (bl_cfg_line_dir == P10_BL_LINE_DIR_CCW)
                {
                    bl_circle_dir = DIR_CCW;
                }
                else
                {
                    // Left hits angled '/' line first -> acute forward turn is CW;
                    // Right hits angled '\' line first -> acute forward turn is CCW.
                    bl_circle_dir = (bl_first_hit == DETECTOR_LEFT) ? DIR_CW : DIR_CCW;
                }
                P10_Refresh_IMU_Now();
                bl_turn_start_hdg = bl_cached_hdg;
                bl_imu_div        = RESET_STATE;
                bl_state_ticks    = RESET_STATE;
                bl_state          = BL_STATE_ALIGN_TURN;
                IoT_Request_Telemetry();
                Display_Trigger_Backlight();
                display_changed = TRUE;
            }
            break;

        case BL_STATE_ALIGN_TURN:
        {
            unsigned int tl = RESET_STATE;
            unsigned int tr = RESET_STATE;
            unsigned int pl;
            unsigned int pr;
            int abs_yaw = (bl_cached_yaw < 0) ? -bl_cached_yaw : bl_cached_yaw;
            int d_rot = bno055_present ? PID_Compute_Heading_Error(bl_cached_hdg, bl_turn_start_hdg) : 0;
            int rot_deg = (d_rot < 0) ? -d_rot : d_rot;
            int rel_hdg = bno055_present ? PID_Compute_Heading_Error(bl_cached_hdg, bl_drive_hdg) : 0;
            Cal_Speed_Tier_t tier = (bl_state_ticks >= P10_BL_ALIGN_STALL_TICKS && abs_yaw < P10_BL_ALIGN_STALL_DPS)
                                    ? SPEED_TIER_SLOW : SPEED_TIER_CRAWL;
            unsigned char line_pos;
            unsigned char inner_black;
            unsigned char any_black;
            unsigned char min_ok;
            unsigned char aligned;
            unsigned char timed_out;

            Set_DAC_Target(Cal_Get_Speed_DAC(tier));
            Cal_Get_Tier_Trim(SPEED_TIER_SLOW, &tl, &tr);
            pl = (PWM_FULL > tl) ? (PWM_FULL - tl) : PWM_FULL;
            pr = (PWM_FULL > tr) ? (PWM_FULL - tr) : PWM_FULL;
            if (bl_circle_dir == DIR_CW) Spin_Clockwise(pl, pr);
            else                         Spin_Counterclockwise(pl, pr);

            Get_Line_Sensors_Atomic(&adc_l, &adc_r);
            line_pos = Evaluate_Line_Position();
            inner_black = (bl_circle_dir == DIR_CW) ? (adc_r >= thresh_black_right) : (adc_l >= thresh_black_left);
            any_black = (adc_l >= thresh_black_left || adc_r >= thresh_black_right) ? TRUE : FALSE;
            if (bl_pad8_track)
            {
                min_ok = bno055_present ? (rot_deg >= P10_BL_ALIGN_PAD8_MIN_DEG)
                                        : (bl_state_ticks >= P10_BL_ALIGN_MIN_TICKS);
                aligned = min_ok && ((line_pos == LINE_CENTER) ||
                                     (((rot_deg >= P10_BL_ALIGN_INNER_DEG) || !bno055_present) && any_black));
                timed_out = (bl_state_ticks >= P10_BL_ALIGN_TIMEOUT_TICKS) ||
                            (bno055_present &&
                             ((rot_deg >= P10_BL_ALIGN_PAD8_MAX_DEG) ||
                              (bl_circle_dir == DIR_CW && rel_hdg >= P10_BL_ALIGN_PAD8_MAX_DEG)));
            }
            else
            {
                min_ok = (bl_state_ticks >= P10_BL_ALIGN_MIN_TICKS) || (rot_deg >= P10_BL_ALIGN_MIN_DEG);
                aligned = min_ok && ((line_pos == LINE_CENTER) ||
                                     (((rot_deg >= P10_BL_ALIGN_INNER_DEG) || !bno055_present) && inner_black));
                timed_out = (bl_state_ticks >= P10_BL_ALIGN_TIMEOUT_TICKS) ||
                            (bno055_present && rot_deg >= P10_BL_ALIGN_MAX_DEG);
            }

            if (aligned || timed_out)
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                bl_state_ticks = RESET_STATE;
                bl_state = BL_STATE_TURN_PAUSE;
                IoT_Request_Telemetry();
                Display_Trigger_Backlight();
                display_changed = TRUE;
            }
            break;
        }

        case BL_STATE_TURN_PAUSE:
            All_Motors_Off();
            Set_DAC_Target(DAC_BRAKE_VALUE);
            if (bl_state_ticks >= P10_BL_PAUSE_TICKS)
            {
                P10_Refresh_IMU_Now();
                bl_prev_hdg       = bl_cached_hdg;
                bl_monotone_deg   = RESET_STATE;
                bl_reverse_deg    = RESET_STATE;
                bl_travel_ticks   = RESET_STATE;
                bl_was_offline    = FALSE;
                bl_offline_ticks  = RESET_STATE;
                if (bl_pad8_track && bl_cfg_line_dir == P10_BL_LINE_DIR_CW)
                {
                    Get_Line_Sensors_Atomic(&adc_l, &adc_r);
                    bl_last_line_side = (adc_r >= thresh_gray_right && adc_l < thresh_gray_left)
                                        ? DETECTOR_RIGHT : DETECTOR_LEFT;
                }
                else
                {
                    bl_last_line_side = (bl_circle_dir == DIR_CW) ? DETECTOR_RIGHT : DETECTOR_LEFT;
                }
                bl_imu_div        = RESET_STATE;
                bl_state_ticks    = RESET_STATE;
                bl_state          = BL_STATE_TRAVEL;
                IoT_Request_Telemetry();
                Display_Trigger_Backlight();
                display_changed   = TRUE;
            }
            break;

        case BL_STATE_TRAVEL:
        {
            unsigned char circle_entered = FALSE;

            bl_travel_ticks += elapsed_ticks;
            P10_Step_Line_Follow(elapsed_ticks);

            if (bno055_present && bl_imu_div == RESET_STATE)
            {
                int d_hdg = PID_Compute_Heading_Error(bl_cached_hdg, bl_prev_hdg);
                bl_prev_hdg = bl_cached_hdg;

                if (d_hdg != 0)
                {
                    unsigned char same_sign = (bl_monotone_deg == 0) ||
                                              ((bl_monotone_deg > 0) && (d_hdg > 0)) ||
                                              ((bl_monotone_deg < 0) && (d_hdg < 0));
                    unsigned int abs_d = (unsigned int)((d_hdg < 0) ? -d_hdg : d_hdg);

                    if (same_sign)
                    {
                        bl_monotone_deg += d_hdg;
                        bl_reverse_deg = (bl_reverse_deg > abs_d) ? (bl_reverse_deg - abs_d) : 0U;
                    }
                    else
                    {
                        bl_reverse_deg += abs_d;
                        if (bl_reverse_deg >= P10_BL_SCURVE_REVERSE_DEG)
                        {
                            bl_monotone_deg = (d_hdg > 0) ? (int)bl_reverse_deg : -(int)bl_reverse_deg;
                            bl_reverse_deg = 0U;
                        }
                    }
                }

                if (bl_travel_ticks >= P10_BL_TRAVEL_MIN_TICKS)
                {
                    int abs_mono = (bl_monotone_deg < 0) ? -bl_monotone_deg : bl_monotone_deg;
                    if (abs_mono >= P10_BL_CIRCLE_DETECT_DEG)
                    {
                        bl_circle_dir = (bl_monotone_deg >= 0) ? DIR_CW : DIR_CCW;
                        circle_entered = TRUE;
                    }
                }
            }

            if (!circle_entered && bl_pad8_track && bl_cfg_line_dir == P10_BL_LINE_DIR_CW &&
                bno055_present && bl_recover_count < P10_BL_MAX_RECOVERIES &&
                bl_monotone_deg < P10_BL_PAD8_RECOVER_MAX_ARC)
            {
                int rel_hdg = PID_Compute_Heading_Error(bl_cached_hdg, bl_drive_hdg);
                if (rel_hdg >= P10_BL_PAD8_RECOVER_DEG)
                {
                    bl_recover_count++;
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    bl_state_ticks = RESET_STATE;
                    bl_state = BL_STATE_TRAVEL_RECOVER;
                    break;
                }
            }

            if (!circle_entered && bl_travel_ticks >= P10_BL_CIRCLE_FALLBACK_TICKS)
            {
                circle_entered = TRUE;
            }

            if (circle_entered)
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                bl_state_ticks = RESET_STATE;
                bl_state = BL_STATE_CIRCLE_PAUSE;
                IoT_Request_Telemetry();
                Display_Trigger_Backlight();
                display_changed = TRUE;
            }
            break;
        }

        case BL_STATE_TRAVEL_RECOVER:
        {
            unsigned int tl = RESET_STATE;
            unsigned int tr = RESET_STATE;
            unsigned int pl;
            unsigned int pr;
            int abs_yaw = (bl_cached_yaw < 0) ? -bl_cached_yaw : bl_cached_yaw;
            int rel_hdg = bno055_present ? PID_Compute_Heading_Error(bl_cached_hdg, bl_drive_hdg) : 0;
            Cal_Speed_Tier_t tier = (bl_state_ticks >= P10_BL_ALIGN_STALL_TICKS && abs_yaw < P10_BL_ALIGN_STALL_DPS)
                                    ? SPEED_TIER_SLOW : SPEED_TIER_CRAWL;
            unsigned char any_black;

            if (bl_state_ticks < P7_DEADTIME_TICKS)
            {
                All_Motors_Off();
                break;
            }

            Set_DAC_Target(Cal_Get_Speed_DAC(tier));
            Cal_Get_Tier_Trim(SPEED_TIER_SLOW, &tl, &tr);
            pl = (PWM_FULL > tl) ? (PWM_FULL - tl) : PWM_FULL;
            pr = (PWM_FULL > tr) ? (PWM_FULL - tr) : PWM_FULL;
            Spin_Counterclockwise(pl, pr);

            Get_Line_Sensors_Atomic(&adc_l, &adc_r);
            any_black = (adc_l >= thresh_black_left || adc_r >= thresh_black_right) ? TRUE : FALSE;

            if ((rel_hdg <= P10_BL_RECOVER_LOCK_DEG && rel_hdg >= P10_BL_RECOVER_MIN_DEG && any_black) ||
                (rel_hdg <= P10_BL_RECOVER_MIN_DEG) ||
                (bl_state_ticks >= P10_BL_ALIGN_TIMEOUT_TICKS))
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                bl_prev_hdg       = bl_cached_hdg;
                bl_monotone_deg   = RESET_STATE;
                bl_reverse_deg    = RESET_STATE;
                bl_was_offline    = FALSE;
                bl_offline_ticks  = RESET_STATE;
                bl_last_line_side = (rel_hdg <= P10_BL_RECOVER_RIGHT_HANDOFF) ? DETECTOR_RIGHT : DETECTOR_LEFT;
                bl_imu_div        = RESET_STATE;
                bl_state_ticks    = RESET_STATE;
                bl_state          = BL_STATE_TRAVEL;
            }
            break;
        }

        case BL_STATE_CIRCLE_PAUSE:
            All_Motors_Off();
            Set_DAC_Target(DAC_BRAKE_VALUE);
            if (bl_state_ticks >= P10_BL_PAUSE_TICKS)
            {
                P10_Refresh_IMU_Now();
                bl_prev_hdg         = bl_cached_hdg;
                bl_circle_accum_deg = RESET_STATE;
                bl_lap_count        = RESET_STATE;
                bl_was_offline      = FALSE;
                bl_offline_ticks    = RESET_STATE;
                bl_imu_div          = RESET_STATE;
                bl_state_ticks      = RESET_STATE;
                bl_state            = BL_STATE_CIRCLING;
                IoT_Request_Telemetry();
                Display_Trigger_Backlight();
                display_changed     = TRUE;
            }
            break;

        case BL_STATE_CIRCLING:
            P10_Step_Line_Follow(elapsed_ticks);
            if (bno055_present && bl_imu_div == RESET_STATE)
            {
                int d_hdg = PID_Compute_Heading_Error(bl_cached_hdg, bl_prev_hdg);
                int step = (bl_circle_dir == DIR_CW) ? d_hdg : -d_hdg;
                bl_prev_hdg = bl_cached_hdg;
                bl_circle_accum_deg += step;

                if (bl_circle_accum_deg <= P10_BL_CIRCLE_FLIP_DEG)
                {
                    bl_circle_dir = (bl_circle_dir == DIR_CW) ? DIR_CCW : DIR_CW;
                    bl_circle_accum_deg = -bl_circle_accum_deg;
                }

                while (bl_circle_accum_deg >= P10_BL_LAP_DEGREES)
                {
                    bl_circle_accum_deg -= P10_BL_LAP_DEGREES;
                    if (bl_lap_count < P10_BL_MAX_LAP_DISPLAY)
                    {
                        bl_lap_count++;
                    }
                    IoT_Request_Telemetry();
                }
            }
            break;

        case BL_STATE_EXIT_SETTLE:
            All_Motors_Off();
            Set_DAC_Target(DAC_BRAKE_VALUE);
            if (bl_state_ticks >= P10_BL_EXIT_SETTLE_TICKS)
            {
                int delta = (bl_exit_override == P10_BL_EXIT_LEFT) ? -P10_BL_EXIT_TURN_DEG
                            : ((bl_exit_override == P10_BL_EXIT_RIGHT) ? P10_BL_EXIT_TURN_DEG
                            : ((bl_circle_dir == DIR_CW) ? -P10_BL_EXIT_TURN_DEG : P10_BL_EXIT_TURN_DEG));
                bl_fallback_cw = (delta > 0) ? TRUE : FALSE;
                if (bno055_present)
                {
                    Cal_Turn_Start_Tier(&bl_turn_sess, bl_cached_hdg, delta,
                                        FALSE, P10_BL_TURN_TIMEOUT_TICKS, SPEED_TIER_MED);
                }
                bl_state_ticks = RESET_STATE;
                bl_state = BL_STATE_EXIT_TURN;
            }
            break;

        case BL_STATE_EXIT_TURN:
            if (bno055_present)
            {
                if (!Cal_Turn_Step(&bl_turn_sess, bl_cached_hdg, bl_cached_yaw, elapsed_ticks))
                {
                    break;
                }
            }
            else if (bl_state_ticks < P10_TURN_FALLBACK_TICKS)
            {
                Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_MED));
                if (bl_fallback_cw) Spin_Clockwise(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);
                else                Spin_Counterclockwise(PWM_DRIVE_LEFT, PWM_DRIVE_RIGHT);
                break;
            }
            All_Motors_Off();
            Set_DAC_Target(DAC_BRAKE_VALUE);
            bl_drive_hdg = bl_cached_hdg;
            Cal_Reset_Straight_PID(bl_drive_hdg);
            P10_Reset_Flow_Leg();
            bl_state_ticks   = RESET_STATE;
            bl_state         = BL_STATE_EXIT_DRIVE;
            break;

        case BL_STATE_EXIT_DRIVE:
            P10_Accumulate_Linear_Flow(elapsed_ticks);
            Cal_Drive_Straight_Locked(SPEED_TIER_MED, bl_drive_hdg,
                                      bl_cached_hdg, bl_cached_yaw, TRUE);

            if ((flow_sensor_present && bl_state_ticks >= P10_BL_EXIT_MIN_TICKS &&
                 bl_flow_counts >= Cal_Flow_Target_Cm(P10_BL_EXIT_DRIVE_CM)) ||
                (bl_state_ticks >= P10_BL_EXIT_DRIVE_TIMEOUT_TICKS))
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                Emitter_Off();
                bl_state = BL_STATE_DONE;
                P10_Notify_BL_Complete();
            }
            break;

        case BL_STATE_DONE:
        default:
            All_Motors_Off();
            Set_DAC_Target(DAC_BRAKE_VALUE);
            Emitter_Off();
            break;
    }
}

//------------------------------------------------------------------------------
// Function: P10_BL_Is_Active
// Description: Returns TRUE whenever the BL engine is actively executing or
//              pausing between stages (excludes IDLE and DONE).
// Inputs: None
// Outputs: TRUE if BL owns motion/pauses, FALSE otherwise
//------------------------------------------------------------------------------
unsigned char P10_BL_Is_Active(void)
{
    return (bl_state != BL_STATE_IDLE && bl_state != BL_STATE_DONE) ? TRUE : FALSE;
}

//------------------------------------------------------------------------------
// Function: P10_BL_Get_Stage
// Description: Maps internal BL state into the Project 10 reporting code (0..7).
// Inputs: None
// Outputs: P10_BL_Stage_t cast as unsigned char
//------------------------------------------------------------------------------
unsigned char P10_BL_Get_Stage(void)
{
    switch (bl_state)
    {
        case BL_STATE_AIM_TURN:
        case BL_STATE_APPROACH:
        case BL_STATE_INTERCEPT_BRAKE:
            return (unsigned char)BL_STAGE_START;

        case BL_STATE_INTERCEPT_PAUSE:
            return (unsigned char)BL_STAGE_INTERCEPT;

        case BL_STATE_ALIGN_TURN:
        case BL_STATE_TURN_PAUSE:
            return (unsigned char)BL_STAGE_TURN;

        case BL_STATE_TRAVEL:
        case BL_STATE_TRAVEL_RECOVER:
            return (unsigned char)BL_STAGE_TRAVEL;

        case BL_STATE_CIRCLE_PAUSE:
        case BL_STATE_CIRCLING:
            return (unsigned char)BL_STAGE_CIRCLE;

        case BL_STATE_EXIT_SETTLE:
        case BL_STATE_EXIT_TURN:
        case BL_STATE_EXIT_DRIVE:
            return (unsigned char)BL_STAGE_EXIT;

        case BL_STATE_DONE:
            return (unsigned char)BL_STAGE_STOP;

        case BL_STATE_IDLE:
        default:
            return (unsigned char)BL_STAGE_NONE;
    }
}

//------------------------------------------------------------------------------
// Function: P10_BL_Get_Lap_Count
// Description: Returns number of completed 360-degree circles in BL_STATE_CIRCLING.
// Inputs: None
// Outputs: Completed lap count
//------------------------------------------------------------------------------
unsigned char P10_BL_Get_Lap_Count(void)
{
    return bl_lap_count;
}

//------------------------------------------------------------------------------
// Function: P10_BL_Get_Stage_Label
// Description: Returns the 10-character Project 10 LCD header for the active stage.
// Inputs: None
// Outputs: Pointer to 10-character null-terminated LCD label
//------------------------------------------------------------------------------
const char *P10_BL_Get_Stage_Label(void)
{
    switch (P10_BL_Get_Stage())
    {
        case BL_STAGE_START:     return " BL Start ";
        case BL_STAGE_INTERCEPT: return "Intercept ";
        case BL_STAGE_TURN:      return " BL Turn  ";
        case BL_STAGE_TRAVEL:    return "BL Travel ";
        case BL_STAGE_CIRCLE:    return "BL Circle ";
        case BL_STAGE_EXIT:      return " BL Exit  ";
        case BL_STAGE_STOP:      return " BL Stop  ";
        default:                 return "          ";
    }
}

//------------------------------------------------------------------------------
// Function: P10_BL_Accessed_I2C
// Description: Returns and clears the single-tick I2C contention suppression flag.
// Inputs: None
// Outputs: TRUE if BL polled BNO055 or Flow this tick, FALSE otherwise
//------------------------------------------------------------------------------
unsigned char P10_BL_Accessed_I2C(void)
{
    unsigned char v = bl_accessed_i2c;
    bl_accessed_i2c = FALSE;
    return v;
}
