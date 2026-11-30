//==============================================================================
// File Name: calibration.c
// Description: Implementation of vehicle motor minimum voltage (Vmin) discovery,
//              straight-line PWM trim optimization, precision heading turns,
//              and obstacle ToF accuracy calibration for MSP430FR2355.
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+ / TI CGT MSP430 v21.6+
//==============================================================================

#include "Include/calibration.h"
#include "Include/macros.h"
#include "Include/functions.h"
#include "Include/ports.h"
#include "Include/serial.h"
#include "Include/bno055.h"
#include "Include/vl53l0x.h"
#include "Include/optical_flow.h"
#include <string.h>
#ifdef __MSP430FR2355__
#include <msp430.h>
#endif

#define CAL_MAGIC_VALID   (0xA55A)

// Persistent calibration stored directly in non-volatile FRAM
#pragma PERSISTENT(fram_cal)
Vehicle_Calibration_t fram_cal = {
    DEFAULT_DAC_VMIN_LEFT,
    DEFAULT_DAC_VMIN_RIGHT,
    DEFAULT_TRIM_FAST_LEFT,
    DEFAULT_TRIM_FAST_RIGHT,
    DEFAULT_TRIM_MED_LEFT,
    DEFAULT_TRIM_MED_RIGHT,
    DEFAULT_TRIM_SLOW_LEFT,
    DEFAULT_TRIM_SLOW_RIGHT,
    DEFAULT_PWM_TRIM_LEFT,
    DEFAULT_PWM_TRIM_RIGHT,
    DEFAULT_CRAWL_TRIM_LEFT,
    DEFAULT_CRAWL_TRIM_RIGHT,
    DEFAULT_FLOW_COUNTS_PER_CM,
    DEFAULT_TOF_OFFSET_MM,
    DEFAULT_TURN_DECEL_DEG,
    DEFAULT_TOF_STOP_MM
};

#pragma PERSISTENT(fram_cal_magic)
unsigned int fram_cal_magic = 0x0000;

// Global calibration profile in RAM (mirrored to/from fram_cal)
Vehicle_Calibration_t car_cal;
volatile Cal_State_t cal_state = CAL_STATE_IDLE;

// Internal state tracking
static unsigned int  cal_ticks = 0;
static unsigned int  cal_sub_timer = 0;
static unsigned int  current_dac = DAC_INIT_VALUE;
static int           trim_start_heading = 0;
static int           trim_flow_ref_heading = 0;
static int           trim_heading_error = 0;
static int           turn_target_heading = 0;
static unsigned char suite_sub_iter = 0;
static unsigned int  fwd_ticks_actual = 0;
static unsigned char consec_breakaway = 0;
static int           suite_start_heading = 0;
static Cal_State_t   pre_start_next_state = CAL_STATE_IDLE;
static Cal_Turn_Session_t cal_turn_sess;
static int           cal_straight_integral = 0;
static unsigned char cal_straight_div = 0;
static unsigned char cal_accessed_i2c = FALSE;
static int           cached_cal_heading = 0;
static int           cached_cal_yaw = 0;
static unsigned char imu_poll_div = 0;
static unsigned char flow_poll_div = 0;
static unsigned char suite_tof_phase = 0;
static unsigned char suite_tof_blocked_hits = 0;
static unsigned char suite_blocked_abort = FALSE;
static unsigned char tof_cal_flushed = FALSE;
static unsigned char tof_cal_count = 0;
static unsigned int  tof_cal_samples[TOF_STOP_CAL_SAMPLES];
static unsigned char tof_cal_ok = FALSE;

extern volatile unsigned int time_ticks_5ms;
extern volatile unsigned char display_changed;
extern char display_line[DISPLAY_LINES][MAX_CHARS];

//------------------------------------------------------------------------------
// Helper: Unified Speed Tier & Trim Accessors (Zero arbitrary DAC constants)
//------------------------------------------------------------------------------
unsigned int Cal_Get_Vmin_Effective(void)
{
    unsigned int vl = car_cal.dac_vmin_left;
    unsigned int vr = car_cal.dac_vmin_right;
    if (vl < 1500U || vl > 2300U) vl = DEFAULT_DAC_VMIN_LEFT;
    if (vr < 1500U || vr > 2300U) vr = DEFAULT_DAC_VMIN_RIGHT;
    // Lower DAC = higher rail voltage: select higher-voltage wheel so neither stalls
    return (vl < vr) ? vl : vr;
}

unsigned int Cal_Get_Speed_DAC(Cal_Speed_Tier_t tier)
{
    unsigned int vmin = Cal_Get_Vmin_Effective();
    unsigned int dac;
    switch (tier)
    {
        case SPEED_TIER_CRAWL:
            dac = (vmin > 65U) ? (vmin - 65U) : vmin;
            if (dac < 1500U) dac = 1500U;
            if (dac > 2250U) dac = 2250U;
            break;

        case SPEED_TIER_SLOW:
            dac = (vmin > 120U) ? (vmin - 120U) : vmin;
            if (dac < 1400U) dac = 1400U;
            if (dac > 2150U) dac = 2150U;
            break;

        case SPEED_TIER_FAST:
            dac = (vmin > 450U) ? (vmin - 450U) : DAC_TARGET_6V;
            if (dac < DAC_TARGET_6V) dac = DAC_TARGET_6V;
            if (dac > 1750U) dac = 1750U;
            break;

        case SPEED_TIER_MED:
        default:
            dac = (vmin > 250U) ? (vmin - 250U) : DAC_TARGET_6V;
            if (dac < DAC_TARGET_6V) dac = DAC_TARGET_6V;
            if (dac > 1950U) dac = 1950U;
            break;
    }
    return dac;
}

void Cal_Get_Tier_Trim(Cal_Speed_Tier_t tier, unsigned int *trim_l, unsigned int *trim_r)
{
    unsigned int tl, tr;
    switch (tier)
    {
        case SPEED_TIER_FAST:
            tl = car_cal.trim_fast_left;
            tr = car_cal.trim_fast_right;
            break;
        case SPEED_TIER_MED:
            tl = car_cal.trim_med_left;
            tr = car_cal.trim_med_right;
            break;
        case SPEED_TIER_SLOW:
        case SPEED_TIER_CRAWL:
        default:
            tl = car_cal.trim_slow_left;
            tr = car_cal.trim_slow_right;
            break;
    }
    if (trim_l) *trim_l = tl;
    if (trim_r) *trim_r = tr;
}

// Open-loop drive strictly for Motor Calibration Suite feedforward discovery
void Cal_Drive_Straight_OpenLoop(Cal_Speed_Tier_t tier, unsigned char is_forward)
{
    unsigned int tl = 0, tr = 0;
    unsigned int eff_l, eff_r;
    Set_DAC_Target(Cal_Get_Speed_DAC(tier));
    Cal_Get_Tier_Trim(tier, &tl, &tr);
    eff_l = (PWM_FULL > tl) ? (PWM_FULL - tl) : PWM_FULL;
    eff_r = (PWM_FULL > tr) ? (PWM_FULL - tr) : PWM_FULL;
    if (is_forward) Move_Forward(eff_l, eff_r);
    else Move_Reverse(eff_l, eff_r);
}

void Cal_Reset_Straight_PID(int target_heading)
{
    (void)target_heading;
    cal_straight_integral = 0;
    cal_straight_div      = 0;
}

// Shared closed-loop straight-line controller parameterized by DAC target & trim tier
static void Cal_Apply_Locked_Drive(unsigned int dac_target, Cal_Speed_Tier_t trim_tier,
                                   int target_heading, int cur_heading, int yaw_rate,
                                   unsigned char is_forward)
{
    unsigned int tl = 0, tr = 0;
    unsigned int eff_l, eff_r;
    Set_DAC_Target(dac_target);
    Cal_Get_Tier_Trim(trim_tier, &tl, &tr);

    if (bno055_present)
    {
        int err = PID_Compute_Heading_Error(target_heading, cur_heading);
        int corr;
        int net;

        if (++cal_straight_div >= 4)
        {
            cal_straight_div = 0;
            if (err > 1 || err < -1)
            {
                cal_straight_integral += err;
                if (cal_straight_integral > 160)  cal_straight_integral = 160;
                if (cal_straight_integral < -160) cal_straight_integral = -160;
            }
        }

        // Heading error P + I minus gyro yaw-rate D damping
        corr = (err * 12) + (cal_straight_integral >> 1) - yaw_rate;
        if (corr > 250)  corr = 250;
        if (corr < -250) corr = -250;
        if (!is_forward) corr = -corr;

        net = (int)tl - (int)tr - corr;
        if (net > 350)  net = 350;
        if (net < -350) net = -350;
        eff_l = (net > 0) ? (PWM_FULL - (unsigned int)net) : PWM_FULL;
        eff_r = (net < 0) ? (PWM_FULL - (unsigned int)(-net)) : PWM_FULL;
    }
    else
    {
        eff_l = (PWM_FULL > tl) ? (PWM_FULL - tl) : PWM_FULL;
        eff_r = (PWM_FULL > tr) ? (PWM_FULL - tr) : PWM_FULL;
    }

    if (is_forward) Move_Forward(eff_l, eff_r);
    else Move_Reverse(eff_l, eff_r);
}

// Universal 9-DOF Closed-Loop Straight Drive (Forward & Reverse)
// Feedforward speed-tier trim + BNO055 heading PI + gyro yaw-rate damping
void Cal_Drive_Straight_Locked(Cal_Speed_Tier_t tier, int target_heading,
                               int cur_heading, int yaw_rate, unsigned char is_forward)
{
    Cal_Apply_Locked_Drive(Cal_Get_Speed_DAC(tier), tier, target_heading,
                           cur_heading, yaw_rate, is_forward);
}

static void Apply_Trimmed_Spin(unsigned char cw)
{
    unsigned int eff_l = (PWM_FULL > car_cal.pwm_trim_left) ? (PWM_FULL - car_cal.pwm_trim_left) : PWM_FULL;
    unsigned int eff_r = (PWM_FULL > car_cal.pwm_trim_right) ? (PWM_FULL - car_cal.pwm_trim_right) : PWM_FULL;
    if (cw) Spin_Clockwise(eff_l, eff_r);
    else    Spin_Counterclockwise(eff_l, eff_r);
}

//------------------------------------------------------------------------------
// Proportional DAC speed interpolation across mag=1..4 (division-free)
//------------------------------------------------------------------------------
unsigned int Cal_Get_Arcade_DAC(Cal_Speed_Tier_t max_tier, unsigned char mag)
{
    unsigned int crawl_dac = Cal_Get_Speed_DAC(SPEED_TIER_CRAWL);
    unsigned int top_dac   = Cal_Get_Speed_DAC(max_tier);
    unsigned int diff;

    if (mag <= 1U) return crawl_dac;
    if (mag >= 4U || crawl_dac <= top_dac) return top_dac;

    diff = crawl_dac - top_dac;
    if (mag == 2U) return crawl_dac - (unsigned int)(((unsigned long)diff * 21UL) >> 6);
    return crawl_dac - (unsigned int)(((unsigned long)diff * 43UL) >> 6);
}

//------------------------------------------------------------------------------
// Differential Arcade Drive & In-Place Spin for Continuous Wi-Fi RC
// thr_step:   -4..+4 (<0 Reverse, 0 Spin/Stop, >0 Forward)
// steer_step: -4..+4 (<0 Left, 0 Straight, >0 Right)
// Speed is governed 100% by SAC3 DAC booster voltage (magnitude 1..4).
// Active motors strictly run at full PWM_FULL minus calibrated straight trim;
// arc curvature uses non-PWM inside-wheel cadence gating (WHEEL_OFF vs full)
// matching Project 7 line-follow steering without lowering motor PWM duty.
//------------------------------------------------------------------------------
void Cal_Drive_Arcade(Cal_Speed_Tier_t tier, signed char thr_step, signed char steer_step)
{
    static unsigned char arcade_arc_phase = 0U;
    unsigned int tl = 0, tr = 0;
    unsigned int eff_l, eff_r;
    unsigned int abs_thr, abs_steer, mag;
    unsigned char inside_on = TRUE;

    if (thr_step == 0 && steer_step == 0)
    {
        arcade_arc_phase = 0U;
        All_Motors_Off();
        Set_DAC_Target(DAC_BRAKE_VALUE);
        return;
    }

    abs_thr   = (unsigned int)((thr_step < 0) ? -thr_step : thr_step);
    abs_steer = (unsigned int)((steer_step < 0) ? -steer_step : steer_step);
    if (abs_thr > 4U)   abs_thr = 4U;
    if (abs_steer > 4U) abs_steer = 4U;
    mag = (abs_thr > abs_steer) ? abs_thr : abs_steer;

    Set_DAC_Target(Cal_Get_Arcade_DAC(tier, (unsigned char)mag));
    Cal_Get_Tier_Trim((mag <= 1U) ? SPEED_TIER_CRAWL : tier, &tl, &tr);
    eff_l = (PWM_FULL > tl) ? (PWM_FULL - tl) : PWM_FULL;
    eff_r = (PWM_FULL > tr) ? (PWM_FULL - tr) : PWM_FULL;

    if (thr_step == 0)
    {
        arcade_arc_phase = 0U;
        if (steer_step > 0) Spin_Clockwise(eff_l, eff_r);
        else Spin_Counterclockwise(eff_l, eff_r);
        return;
    }

    if (abs_steer > 0U)
    {
        unsigned char p = arcade_arc_phase;
        arcade_arc_phase = (unsigned char)((arcade_arc_phase + 1U) & 0x03U);
        if (abs_steer == 1U)      inside_on = (p != 3U) ? TRUE : FALSE;         // 3/4 phases ON (wide arc)
        else if (abs_steer == 2U) inside_on = ((p & 0x01U) == 0U) ? TRUE : FALSE; // 2/4 phases ON (med arc)
        else if (abs_steer == 3U) inside_on = (p == 0U) ? TRUE : FALSE;         // 1/4 phases ON (tight arc)
        else                      inside_on = FALSE;                            // Pure inside WHEEL_OFF pivot

        if (!inside_on)
        {
            if (steer_step > 0) eff_r = WHEEL_OFF;
            else                eff_l = WHEEL_OFF;
        }
    }
    else
    {
        arcade_arc_phase = 0U;
    }

    if (thr_step > 0) Move_Forward(eff_l, eff_r);
    else Move_Reverse(eff_l, eff_r);
}

void Cal_Drive_Arcade_Locked(Cal_Speed_Tier_t tier, signed char thr_step,
                             int target_heading, int cur_heading, int yaw_rate)
{
    unsigned int abs_thr = (unsigned int)((thr_step < 0) ? -thr_step : thr_step);
    if (thr_step == 0)
    {
        All_Motors_Off();
        Set_DAC_Target(DAC_BRAKE_VALUE);
        return;
    }
    if (abs_thr > 4U) abs_thr = 4U;
    Cal_Apply_Locked_Drive(Cal_Get_Arcade_DAC(tier, (unsigned char)abs_thr),
                           (abs_thr <= 1U) ? SPEED_TIER_CRAWL : tier,
                           target_heading, cur_heading, yaw_rate,
                           (thr_step > 0) ? TRUE : FALSE);
}

//------------------------------------------------------------------------------
// Unified 2-Phase Self-Correcting Closed-Loop Turn Controller
// Phase A: Vmin-anchored Fast/Slow/Crawl spin + forced cmd_dir for ~180 deg turns
// Phase B: Counter-torque snub pulse -> 100ms Settle -> Breakaway-assisted Correct
//------------------------------------------------------------------------------
void Cal_Turn_Start_Tier(Cal_Turn_Session_t *s, int start_heading, int delta_deg,
                         unsigned char direct_lock, unsigned int timeout_ticks,
                         Cal_Speed_Tier_t max_tier)
{
    int target;
    int abs_delta = (delta_deg < 0) ? -delta_deg : delta_deg;
    if (!s) return;

    target = start_heading + delta_deg;
    while (target >= 360) target -= 360;
    while (target < 0)    target += 360;

    if (max_tier > SPEED_TIER_MED) max_tier = SPEED_TIER_MED;

    s->phase             = TURN_PHASE_SPIN;
    s->target_heading    = target;
    s->rotated_deg       = 0;
    s->last_heading      = start_heading;
    s->cmd_dir           = (delta_deg >= 0) ? 1 : -1;
    s->direct_lock       = (direct_lock || abs_delta <= 165) ? TRUE : FALSE;
    s->max_tier          = max_tier;
    s->phase_ticks       = 0;
    s->snub_ticks_target = 0;
    s->snub_cw           = 0;
    s->spin_cw           = (delta_deg >= 0) ? 1U : 0U;
    s->corr_attempts     = 0;
    s->total_ticks       = 0;
    s->timeout_ticks     = (timeout_ticks > 0) ? timeout_ticks : 800U;
    s->corr_start_err    = 0;
    s->prev_settle_sign  = 0;
    s->first_settle_err  = 0;
    s->final_err_deg     = 0;

    turn_target_heading  = target;

    if (abs_delta > 35)
    {
        Set_DAC_Target(Cal_Get_Speed_DAC(max_tier));
    }
    else
    {
        Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_SLOW));
    }
}

void Cal_Turn_Start(Cal_Turn_Session_t *s, int start_heading, int delta_deg,
                    unsigned char direct_lock, unsigned int timeout_ticks)
{
    Cal_Turn_Start_Tier(s, start_heading, delta_deg, direct_lock, timeout_ticks, SPEED_TIER_MED);
}

unsigned char Cal_Turn_Step(Cal_Turn_Session_t *s, int cur_heading, int yaw_rate, unsigned int elapsed_ticks)
{
    int err;
    int abs_err;
    int abs_yaw = (yaw_rate < 0) ? -yaw_rate : yaw_rate;

    if (!s) return TRUE;
    if (s->phase == TURN_PHASE_DONE) return TRUE;

    s->total_ticks += elapsed_ticks;
    s->phase_ticks += elapsed_ticks;
    if (s->total_ticks >= s->timeout_ticks)
    {
        err = PID_Compute_Heading_Error(s->target_heading, cur_heading);
        s->final_err_deg = err;
        All_Motors_Off();
        Set_DAC_Target(DAC_BRAKE_VALUE);
        s->phase = TURN_PHASE_DONE;
        return TRUE;
    }

    err = PID_Compute_Heading_Error(s->target_heading, cur_heading);
    if (!s->direct_lock)
    {
        int step_d = PID_Compute_Heading_Error(cur_heading, s->last_heading);
        if (step_d == -180 && s->cmd_dir > 0) step_d = 180;
        else if (step_d == 180 && s->cmd_dir < 0) step_d = -180;
        s->rotated_deg += step_d;
        s->last_heading = cur_heading;
        // Wait until rotation is clearly past halfway (>= 90 deg in cmd_dir) before engaging
        // shortest-path direct lock so +/-180 deg turns never flip to the opposite side.
        if (((s->cmd_dir > 0 && s->rotated_deg >= 90) ||
             (s->cmd_dir < 0 && s->rotated_deg <= -90)) &&
            (err >= -110 && err <= 110))
        {
            s->direct_lock = TRUE;
        }
    }
    abs_err = (err < 0) ? -err : err;

    switch (s->phase)
    {
        case TURN_PHASE_SPIN:
        {
            int decel_cfg    = (car_cal.turn_decel_deg >= 6 && car_cal.turn_decel_deg <= 45)
                               ? car_cal.turn_decel_deg : DEFAULT_TURN_DECEL_DEG;
            int delta_cfg    = decel_cfg - DEFAULT_TURN_DECEL_DEG;
            int trim_lead    = (delta_cfg >= 0) ? (delta_cfg >> 1) : -((-delta_cfg) >> 1);
            int lead_deg     = 2 + (abs_yaw >> 3) + trim_lead;
            if (lead_deg < 2)  lead_deg = 2;
            if (lead_deg > 28) lead_deg = 28;

            if (s->direct_lock && (abs_err <= TURN_DEADBAND_DEG || abs_err <= lead_deg))
            {
                if (abs_yaw > TURN_SNUB_MIN_YAW_DPS)
                {
                    unsigned char moving_cw = (yaw_rate > 0) ? 1U : ((yaw_rate < 0) ? 0U : s->spin_cw);
                    unsigned char extra     = (abs_yaw > TURN_SNUB_FAST_YAW_DPS)
                                              ? TURN_SNUB_FAST_EXTRA_TICKS : TURN_SNUB_MED_EXTRA_TICKS;
                    s->snub_ticks_target = (unsigned char)(P7_DEADTIME_TICKS + extra);
                    s->snub_cw           = moving_cw ? 0U : 1U;
                    s->phase_ticks       = 0;
                    s->phase             = TURN_PHASE_SNUB;
                    Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_SLOW));
                    Apply_Trimmed_Spin(s->snub_cw);
                }
                else
                {
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    s->phase_ticks = 0;
                    s->phase       = TURN_PHASE_SETTLE;
                }
            }
            else
            {
                if (!s->direct_lock || abs_err > TURN_SLOW_ZONE_DEG)
                {
                    Set_DAC_Target(Cal_Get_Speed_DAC(s->max_tier));
                }
                else if (abs_err > TURN_GLIDE_ZONE_DEG)
                {
                    Set_DAC_Target(Cal_Get_Speed_DAC((s->max_tier < SPEED_TIER_SLOW) ? s->max_tier : SPEED_TIER_SLOW));
                }
                else if (abs_yaw < TURN_GLIDE_STALL_DPS && s->phase_ticks >= 4U)
                {
                    Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_SLOW));
                }
                else
                {
                    Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_CRAWL));
                }

                s->spin_cw = s->direct_lock ? ((err > 0) ? 1U : 0U) : ((s->cmd_dir >= 0) ? 1U : 0U);
                Apply_Trimmed_Spin(s->spin_cw);
            }
            break;
        }

        case TURN_PHASE_SNUB:
        {
            unsigned char yaw_arrested = (s->snub_cw == 0U)
                                         ? ((yaw_rate <= TURN_SNUB_STOP_YAW_DPS) ? TRUE : FALSE)
                                         : ((yaw_rate >= -TURN_SNUB_STOP_YAW_DPS) ? TRUE : FALSE);
            if (s->phase_ticks >= s->snub_ticks_target ||
                (s->phase_ticks > P7_DEADTIME_TICKS && yaw_arrested))
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                s->phase_ticks = 0;
                s->phase = TURN_PHASE_SETTLE;
            }
            else
            {
                Apply_Trimmed_Spin(s->snub_cw);
            }
            break;
        }

        case TURN_PHASE_SETTLE:
            All_Motors_Off();
            Set_DAC_Target(DAC_BRAKE_VALUE);
            if (s->phase_ticks >= TURN_SETTLE_TICKS)
            {
                if (s->corr_attempts == 0)
                {
                    s->first_settle_err = err;
                }
                if (abs_err <= TURN_SETTLE_TOL_DEG || s->corr_attempts >= TURN_MAX_CORR_ATTEMPTS)
                {
                    s->final_err_deg = err;
                    s->phase = TURN_PHASE_DONE;
                    return TRUE;
                }
                // Overshoot or undershoot outside tolerance -> ballistic micro-jog pass
                s->corr_attempts++;
                s->corr_start_err = err;
                s->phase_ticks    = 0;
                s->snub_cw        = (err > 0) ? 1U : 0U;
                s->phase          = TURN_PHASE_CORRECT;
                Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_CRAWL));
                Apply_Trimmed_Spin(s->snub_cw);
            }
            break;

        case TURN_PHASE_CORRECT:
        {
            unsigned int abs_start = (unsigned int)((s->corr_start_err < 0) ? -s->corr_start_err : s->corr_start_err);
            unsigned char oscillated = (s->prev_settle_sign != 0 &&
                                        ((s->corr_start_err > 0 && s->prev_settle_sign < 0) ||
                                         (s->corr_start_err < 0 && s->prev_settle_sign > 0)))
                                       ? TRUE : FALSE;
            unsigned int max_corr_ticks;
            unsigned char crossed_target = ((s->snub_cw && err <= 0) || (!s->snub_cw && err >= 0)) ? TRUE : FALSE;
            unsigned char coast_cutoff;
            unsigned char fast_cutoff;

            if (abs_start <= TURN_CORR_SMALL_ERR_DEG)      max_corr_ticks = TURN_CORR_SMALL_MAX_TICKS;
            else if (abs_start <= TURN_CORR_MED_ERR_DEG)   max_corr_ticks = TURN_CORR_MED_MAX_TICKS;
            else                                           max_corr_ticks = TURN_CORR_LARGE_MAX_TICKS;

            if (oscillated)
            {
                max_corr_ticks -= (max_corr_ticks >> 2);
                if (max_corr_ticks < TURN_CORR_MIN_MAX_TICKS) max_corr_ticks = TURN_CORR_MIN_MAX_TICKS;
            }

            coast_cutoff = (abs_yaw >= TURN_CORR_COAST_MIN_DPS &&
                            abs_err <= (int)(abs_start >> 1) &&
                            abs_err <= TURN_CORR_SMALL_ERR_DEG) ? TRUE : FALSE;
            fast_cutoff  = (abs_yaw > TURN_CORR_FAST_YAW_DPS &&
                            abs_err <= (TURN_SETTLE_TOL_DEG + (abs_yaw >> 4))) ? TRUE : FALSE;

            if (s->phase_ticks >= max_corr_ticks || abs_err <= TURN_DEADBAND_DEG ||
                crossed_target || coast_cutoff || fast_cutoff)
            {
                s->prev_settle_sign = (s->corr_start_err > 0) ? 1 : -1;
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                s->phase_ticks = 0;
                s->phase = TURN_PHASE_SETTLE;
            }
            else
            {
                Cal_Speed_Tier_t jog_tier = (s->phase_ticks >= TURN_CORR_STALL_TICKS &&
                                             abs_yaw < TURN_CORR_STALL_DPS &&
                                             abs_err > TURN_SETTLE_TOL_DEG)
                                            ? SPEED_TIER_SLOW : SPEED_TIER_CRAWL;
                Set_DAC_Target(Cal_Get_Speed_DAC(jog_tier));
                Apply_Trimmed_Spin(s->snub_cw);
            }
            break;
        }

        case TURN_PHASE_DONE:
        default:
            return TRUE;
    }

    return FALSE;
}

// Updates & normalizes speed-specific trim based on forward yaw error
static void Apply_Trim_Update(unsigned int *trim_l, unsigned int *trim_r, int heading_err)
{
    int delta;
    if (heading_err >= -1 && heading_err <= 1)
    {
        return;
    }
    delta = heading_err * 3;
    if (delta > 25)  delta = 25;
    if (delta < -25) delta = -25;
    if (delta > 0)
    {
        *trim_l += (unsigned int)delta;
    }
    else
    {
        *trim_r += (unsigned int)(-delta);
    }
    if (*trim_l > 0 && *trim_r > 0)
    {
        unsigned int m = (*trim_l < *trim_r) ? *trim_l : *trim_r;
        *trim_l -= m;
        *trim_r -= m;
    }
}

long Cal_Flow_Target_Cm(int cm)
{
    unsigned int cpc = car_cal.flow_counts_per_cm;
    if (cpc < 10U) cpc = DEFAULT_FLOW_COUNTS_PER_CM;
    return (long)cpc * (long)cm;
}

//------------------------------------------------------------------------------
// Function: Init_Vehicle_Calibration
// Description: Loads persistent calibration from FRAM if valid magic exists;
//              otherwise defaults to factory presets.
//------------------------------------------------------------------------------
void Init_Vehicle_Calibration(void)
{
    if (fram_cal_magic == CAL_MAGIC_VALID)
    {
        car_cal = fram_cal;
        if (car_cal.flow_counts_per_cm < 10 || car_cal.flow_counts_per_cm > 250)
        {
            car_cal.flow_counts_per_cm = DEFAULT_FLOW_COUNTS_PER_CM;
        }
        if (car_cal.tof_offset_mm < -50 || car_cal.tof_offset_mm > 50)
        {
            car_cal.tof_offset_mm = DEFAULT_TOF_OFFSET_MM;
        }
        if (car_cal.turn_decel_deg < 5 || car_cal.turn_decel_deg > 60)
        {
            car_cal.turn_decel_deg = DEFAULT_TURN_DECEL_DEG;
        }
        if (car_cal.dac_vmin_left < 1600 || car_cal.dac_vmin_left > 2100)
        {
            car_cal.dac_vmin_left = DEFAULT_DAC_VMIN_LEFT;
        }
        if (car_cal.dac_vmin_right < 1600 || car_cal.dac_vmin_right > 2100)
        {
            car_cal.dac_vmin_right = DEFAULT_DAC_VMIN_RIGHT;
        }
        if (car_cal.trim_fast_left > 400 || car_cal.trim_fast_right > 400)
        {
            car_cal.trim_fast_left  = DEFAULT_TRIM_FAST_LEFT;
            car_cal.trim_fast_right = DEFAULT_TRIM_FAST_RIGHT;
        }
        if (car_cal.trim_med_left > 400 || car_cal.trim_med_right > 400)
        {
            car_cal.trim_med_left  = DEFAULT_TRIM_MED_LEFT;
            car_cal.trim_med_right = DEFAULT_TRIM_MED_RIGHT;
        }
        if (car_cal.trim_slow_left > 400 || car_cal.trim_slow_right > 400)
        {
            car_cal.trim_slow_left  = DEFAULT_TRIM_SLOW_LEFT;
            car_cal.trim_slow_right = DEFAULT_TRIM_SLOW_RIGHT;
        }
        if (car_cal.pwm_trim_left > 400 || car_cal.pwm_trim_right > 400)
        {
            car_cal.pwm_trim_left  = DEFAULT_PWM_TRIM_LEFT;
            car_cal.pwm_trim_right = DEFAULT_PWM_TRIM_RIGHT;
        }
        if (car_cal.crawl_trim_left > 400 || car_cal.crawl_trim_right > 400)
        {
            car_cal.crawl_trim_left  = DEFAULT_CRAWL_TRIM_LEFT;
            car_cal.crawl_trim_right = DEFAULT_CRAWL_TRIM_RIGHT;
        }
        if (car_cal.tof_stop_mm < TOF_STOP_MIN_MM || car_cal.tof_stop_mm > TOF_STOP_MAX_MM)
        {
            car_cal.tof_stop_mm = DEFAULT_TOF_STOP_MM;
        }
    }
    else
    {
        static const Vehicle_Calibration_t default_cal = {
            DEFAULT_DAC_VMIN_LEFT,
            DEFAULT_DAC_VMIN_RIGHT,
            DEFAULT_TRIM_FAST_LEFT,
            DEFAULT_TRIM_FAST_RIGHT,
            DEFAULT_TRIM_MED_LEFT,
            DEFAULT_TRIM_MED_RIGHT,
            DEFAULT_TRIM_SLOW_LEFT,
            DEFAULT_TRIM_SLOW_RIGHT,
            DEFAULT_PWM_TRIM_LEFT,
            DEFAULT_PWM_TRIM_RIGHT,
            DEFAULT_CRAWL_TRIM_LEFT,
            DEFAULT_CRAWL_TRIM_RIGHT,
            DEFAULT_FLOW_COUNTS_PER_CM,
            DEFAULT_TOF_OFFSET_MM,
            DEFAULT_TURN_DECEL_DEG,
            DEFAULT_TOF_STOP_MM
        };
        car_cal = default_cal;
    }
    cal_state = CAL_STATE_IDLE;
}

//------------------------------------------------------------------------------
// Function: Save_Vehicle_Calibration_To_FRAM
// Description: Commits current car_cal settings directly to non-volatile FRAM.
//------------------------------------------------------------------------------
void Save_Vehicle_Calibration_To_FRAM(void)
{
#ifdef __MSP430FR2355__
    unsigned int prev_frwp = SYSCFG0 & (PFWP | DFWP);
    SYSCFG0 = FRWPPW;
#endif
    fram_cal = car_cal;
    fram_cal_magic = CAL_MAGIC_VALID;
#ifdef __MSP430FR2355__
    SYSCFG0 = FRWPPW | prev_frwp;
#endif
}

//------------------------------------------------------------------------------
// Function: Get_Cal_Display_Snapshot
// Description: Copies the display-relevant internals into a caller-owned struct.
//              All fields are 16-bit or narrower — single-instruction reads on
//              the MSP430 core, so no critical section is required.
//------------------------------------------------------------------------------
void Get_Cal_Display_Snapshot(Cal_Display_Snapshot_t *out)
{
    if (!out) return;
    out->turn_target_heading  = turn_target_heading;
    out->trim_heading_error   = trim_heading_error;
    out->pre_start_ticks_left = (cal_state == CAL_STATE_PRE_START_DELAY && CAL_PRE_START_TICKS > cal_sub_timer) ?
                                (CAL_PRE_START_TICKS - cal_sub_timer) : 0;
    out->pre_start_next_state = pre_start_next_state;
    out->suite_blocked_abort  = suite_blocked_abort;
    out->tof_cal_ok           = tof_cal_ok;
    out->tof_cal_saved_mm     = car_cal.tof_stop_mm;
}

//------------------------------------------------------------------------------
// Function: Is_Calibration_Active / Is_Calibration_Finished_Hold
//------------------------------------------------------------------------------
unsigned char Is_Calibration_Active(void)
{
    return (cal_state != CAL_STATE_IDLE);
}

unsigned char Is_Calibration_Finished_Hold(void)
{
    return (cal_state == CAL_STATE_SUITE_DONE || cal_state == CAL_STATE_TOF_STOP_DONE);
}

unsigned char Cal_Accessed_I2C_This_Tick(void)
{
    unsigned char v = cal_accessed_i2c;
    cal_accessed_i2c = FALSE;
    return v;
}

static void Start_With_Pre_Delay(Cal_State_t next_state, unsigned char target_serial_port)
{
    (void)target_serial_port;
    All_Motors_Off();
    Set_DAC_Target(DAC_BRAKE_VALUE);
    pre_start_next_state = next_state;
    cal_ticks            = 0;
    cal_sub_timer        = 0;
    imu_poll_div         = 0;
    flow_poll_div        = 0;
    cal_state            = CAL_STATE_PRE_START_DELAY;
    Display_Trigger_Backlight();
    display_changed      = TRUE;
}

//------------------------------------------------------------------------------
// Function: Stop_Calibration
//------------------------------------------------------------------------------
void Stop_Calibration(void)
{
    All_Motors_Off();
    Set_DAC_Target(DAC_BRAKE_VALUE);
    cal_state = CAL_STATE_IDLE;
    pre_start_next_state = CAL_STATE_IDLE;
    cal_ticks = 0;
    cal_sub_timer = 0;
}

void Start_Master_Autonomous_Calibration(unsigned char target_serial_port)
{
    Start_Motor_Suite(target_serial_port);
}

void Start_Motor_Suite(unsigned char target_serial_port)
{
    Start_With_Pre_Delay(CAL_STATE_SUITE_INIT, target_serial_port);
}

//------------------------------------------------------------------------------
// Function: Start_Tof_Stop_Calibration
// Description: Captures 3 fresh VL53L0X samples at the robot's stationary
//              placement and saves median + offset + 15mm coast margin to FRAM.
//------------------------------------------------------------------------------
void Start_Tof_Stop_Calibration(unsigned char target_serial_port, unsigned char use_pre_delay)
{
    (void)target_serial_port;
    All_Motors_Off();
    Set_DAC_Target(DAC_BRAKE_VALUE);
    tof_cal_flushed = FALSE;
    tof_cal_count   = 0U;
    tof_cal_ok      = FALSE;
    if (use_pre_delay)
    {
        Start_With_Pre_Delay(CAL_STATE_TOF_STOP_CAL, target_serial_port);
    }
    else
    {
        pre_start_next_state = CAL_STATE_IDLE;
        cal_ticks            = 0;
        cal_sub_timer        = 0;
        imu_poll_div         = 0;
        flow_poll_div        = 0;
        cal_state            = CAL_STATE_TOF_STOP_CAL;
        Display_Trigger_Backlight();
        display_changed      = TRUE;
    }
}

void Reset_Tof_Stop_Default(void)
{
    car_cal.tof_stop_mm = DEFAULT_TOF_STOP_MM;
    Save_Vehicle_Calibration_To_FRAM();
}

static void Cal_Halt_Brake(void)
{
    All_Motors_Off();
    Set_DAC_Target(DAC_BRAKE_VALUE);
}

static void Cal_Suite_Step_Vmin_Ramp(unsigned int l_pwm, unsigned int r_pwm, int yaw_rate,
                                     unsigned int *out_vmin, unsigned int fallback_vmin,
                                     Cal_State_t hold_state)
{
    int abs_yaw = (yaw_rate < 0) ? -yaw_rate : yaw_rate;
    Move_Forward(l_pwm, r_pwm);
    if (current_dac <= 2400 && abs_yaw >= 4)
    {
        if (++consec_breakaway >= 2)
        {
            *out_vmin = current_dac;
            cal_sub_timer = 0;
            cal_state = hold_state;
            return;
        }
    }
    else
    {
        consec_breakaway = 0;
    }

    if (cal_sub_timer >= VMIN_RAMP_STEP_TICKS)
    {
        cal_sub_timer = 0;
        if (current_dac > (1600 + VMIN_RAMP_DAC_DELTA))
        {
            current_dac -= VMIN_RAMP_DAC_DELTA;
            Set_DAC_Target(current_dac);
        }
        else
        {
            *out_vmin = fallback_vmin;
            cal_state = hold_state;
        }
    }
}

// Compensates open-loop Y optical flow for left-side lever-arm (~7.5 cm from midline)
static long Cal_Get_Suite_Linear_Flow_Y(int heading)
{
    long comp_y = flow_accum_y;
    if (bno055_present)
    {
        int d_hdg = PID_Compute_Heading_Error(heading, trim_flow_ref_heading);
        if (d_hdg != 0)
        {
            unsigned int cpc = (car_cal.flow_counts_per_cm >= 10U)
                               ? car_cal.flow_counts_per_cm : DEFAULT_FLOW_COUNTS_PER_CM;
            unsigned int abs_d = (unsigned int)((d_hdg < 0) ? -d_hdg : d_hdg);
            unsigned long abs_rot = (((unsigned long)abs_d * (unsigned long)cpc * 1072UL) >> 13);
            long rot_counts = (d_hdg > 0) ? (long)abs_rot : -(long)abs_rot;
            comp_y -= rot_counts;
        }
    }
    return (comp_y < 0) ? -comp_y : comp_y;
}

static void Cal_Suite_Init_Leg(Cal_Speed_Tier_t tier, int heading, Cal_State_t next_state)
{
    Flow_Reset_Origin();
    trim_start_heading = heading;
    trim_flow_ref_heading = heading;
    Set_DAC_Target(Cal_Get_Speed_DAC(tier));
    cal_sub_timer = 0;
    flow_poll_div = 0;
    Cal_Drive_Straight_OpenLoop(tier, TRUE);
    cal_state = next_state;
}

static void Cal_Suite_Step_Fwd(Cal_Speed_Tier_t tier, unsigned int dist_cm, unsigned int max_ticks,
                               int heading, Cal_State_t pause_state)
{
    long abs_fy;
    Cal_Drive_Straight_OpenLoop(tier, TRUE);
    if (++flow_poll_div >= 4)
    {
        flow_poll_div = 0;
        Flow_Update_Odometry();
        cal_accessed_i2c = TRUE;
    }
    abs_fy = Cal_Get_Suite_Linear_Flow_Y(heading);
    if (abs_fy >= Cal_Flow_Target_Cm(dist_cm) || cal_sub_timer >= max_ticks)
    {
        fwd_ticks_actual = cal_sub_timer;
        trim_heading_error = PID_Compute_Heading_Error(heading, trim_start_heading);
        All_Motors_Off();
        Set_DAC_Target(DAC_BRAKE_VALUE);
        cal_sub_timer = 0;
        cal_state = pause_state;
    }
}

static void Cal_Suite_Step_Pause(Cal_Speed_Tier_t tier, int heading, Cal_State_t rev_state)
{
    All_Motors_Off();
    if (cal_sub_timer >= 20)
    {
        Flow_Reset_Origin();
        trim_flow_ref_heading = heading;
        cal_sub_timer = 0;
        flow_poll_div = 0;
        Set_DAC_Target(Cal_Get_Speed_DAC(tier));
        Cal_Drive_Straight_OpenLoop(tier, FALSE);
        cal_state = rev_state;
    }
}

static unsigned char Cal_Suite_Step_Rev(Cal_Speed_Tier_t tier, unsigned int dist_cm, int heading,
                                        unsigned int *t_left, unsigned int *t_right)
{
    long abs_fy;
    Cal_Drive_Straight_OpenLoop(tier, FALSE);
    if (++flow_poll_div >= 4)
    {
        flow_poll_div = 0;
        Flow_Update_Odometry();
        cal_accessed_i2c = TRUE;
    }
    abs_fy = Cal_Get_Suite_Linear_Flow_Y(heading);
    if (abs_fy >= Cal_Flow_Target_Cm(dist_cm) || cal_sub_timer >= fwd_ticks_actual)
    {
        All_Motors_Off();
        Set_DAC_Target(DAC_BRAKE_VALUE);
        Apply_Trim_Update(t_left, t_right, trim_heading_error);
        cal_sub_timer = 0;
        return TRUE;
    }
    return FALSE;
}

//------------------------------------------------------------------------------
// Function: Run_Calibration_Tick
// Description: Non-blocking calibration state machine executed once per 5ms tick.
//              Polls BNO055 IMU at 100 Hz (10ms) during active motion/turns and
//              10 Hz (100ms) during static pauses/holds to preserve interrupt latency.
//------------------------------------------------------------------------------
void Run_Calibration_Tick(void)
{
    static unsigned int last_cal_tick = 0;
    unsigned int current_tick = time_ticks_5ms;
    int heading;
    int yaw_rate;
    unsigned char imu_interval;

    if (cal_state == CAL_STATE_IDLE)
    {
        return;
    }

    if (current_tick == last_cal_tick)
    {
        return;
    }
    last_cal_tick = current_tick;

    cal_ticks++;
    cal_sub_timer++;

    // Smart IMU polling cadence: 100ms (20 ticks) in static waits/done holds, 10ms (2 ticks) in active control
    if (cal_state == CAL_STATE_PRE_START_DELAY ||
        cal_state == CAL_STATE_TOF_STOP_CAL ||
        Is_Calibration_Finished_Hold())
    {
        imu_interval = (cal_state == CAL_STATE_PRE_START_DELAY && cal_sub_timer >= (CAL_PRE_START_TICKS - 3)) ? 1 : 20;
    }
    else
    {
        imu_interval = 2; // 100 Hz native BNO055 fusion rate
    }

    if (++imu_poll_div >= imu_interval || cal_sub_timer <= 1)
    {
        imu_poll_div = 0;
        cal_accessed_i2c = TRUE;
        if (BNO055_Read_Motion_Telemetry(&cached_cal_heading, &cached_cal_yaw))
        {
            // Cached heading/yaw updated
        }
    }
    heading  = cached_cal_heading;
    yaw_rate = cached_cal_yaw;

    switch (cal_state)
    {
        //----------------------------------------------------------------------
        // Standardized 1.5s Hands-Off Pre-Start Safety Countdown
        //----------------------------------------------------------------------
        case CAL_STATE_PRE_START_DELAY:
            All_Motors_Off();
            Set_DAC_Target(DAC_BRAKE_VALUE);
            if (cal_sub_timer >= CAL_PRE_START_TICKS)
            {
                cal_sub_timer = 0;
                imu_poll_div  = 0;
                flow_poll_div = 0;
                cal_state = pre_start_next_state;
                Display_Trigger_Backlight();
                display_changed = TRUE;
            }
            break;

        //----------------------------------------------------------------------
        // Mode 3: 3-Speed Motor Trim Suite (Start-Heading Aligned, Open-Loop Trim)
        //----------------------------------------------------------------------
        case CAL_STATE_SUITE_INIT:
            suite_start_heading = heading;
            suite_blocked_abort = FALSE;
            current_dac = DAC_INIT_VALUE;
            Set_DAC_Target(current_dac);
            cal_sub_timer = 0;
            suite_sub_iter = 0;
            consec_breakaway = 0;
            Move_Forward(PWM_DRIVE_LEFT, WHEEL_OFF);
            cal_state = CAL_STATE_SUITE_VMIN_L_RUN;
            break;

        case CAL_STATE_SUITE_VMIN_L_RUN:
            Cal_Suite_Step_Vmin_Ramp(PWM_DRIVE_LEFT, WHEEL_OFF, yaw_rate,
                                     &car_cal.dac_vmin_left, DEFAULT_DAC_VMIN_LEFT,
                                     CAL_STATE_SUITE_VMIN_L_HOLD);
            break;

        case CAL_STATE_SUITE_VMIN_L_HOLD:
            Move_Forward(PWM_DRIVE_LEFT, WHEEL_OFF);
            if (cal_sub_timer >= VMIN_SAMPLE_HOLD_TICKS)
            {
                Cal_Halt_Brake();
                cal_sub_timer = 0;
                cal_state = CAL_STATE_SUITE_VMIN_PAUSE;
            }
            break;

        case CAL_STATE_SUITE_VMIN_PAUSE:
            All_Motors_Off();
            if (cal_sub_timer >= 100) // 500ms pause to let yaw rate decay to 0
            {
                current_dac = DAC_INIT_VALUE;
                Set_DAC_Target(current_dac);
                cal_sub_timer = 0;
                consec_breakaway = 0;
                Move_Forward(WHEEL_OFF, PWM_DRIVE_RIGHT);
                cal_state = CAL_STATE_SUITE_VMIN_R_RUN;
            }
            break;

        case CAL_STATE_SUITE_VMIN_R_RUN:
            Cal_Suite_Step_Vmin_Ramp(WHEEL_OFF, PWM_DRIVE_RIGHT, yaw_rate,
                                     &car_cal.dac_vmin_right, DEFAULT_DAC_VMIN_RIGHT,
                                     CAL_STATE_SUITE_VMIN_R_HOLD);
            break;

        case CAL_STATE_SUITE_VMIN_R_HOLD:
            Move_Forward(WHEEL_OFF, PWM_DRIVE_RIGHT);
            if (cal_sub_timer >= VMIN_SAMPLE_HOLD_TICKS)
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                cal_sub_timer = 0;
                cal_state = CAL_STATE_SUITE_SCAN_INIT;
            }
            break;

        // Re-align directly back to original suite_start_heading (no 360 room scan)
        // and verify fresh post-alignment ToF clearance before 3-speed runs.
        case CAL_STATE_SUITE_SCAN_INIT:
            cal_sub_timer = 0;
            suite_tof_phase = 0;
            suite_tof_blocked_hits = 0;
            Cal_Turn_Start(&cal_turn_sess, heading,
                           PID_Compute_Heading_Error(suite_start_heading, heading),
                           TRUE, 500U);
            cal_state = CAL_STATE_SUITE_SCAN_ALIGN;
            break;

        case CAL_STATE_SUITE_SCAN_ALIGN:
            if (suite_tof_phase == 0U)
            {
                if (Cal_Turn_Step(&cal_turn_sess, heading, yaw_rate, 1U))
                {
                    Cal_Halt_Brake();
                    cal_sub_timer = 0;
                    flow_poll_div = 0;
                    if (!vl53l0x_present)
                    {
                        cal_state = CAL_STATE_SUITE_FAST_7CM_INIT;
                    }
                    else
                    {
                        suite_tof_phase = 1U;
                        suite_tof_blocked_hits = 0U;
                    }
                }
            }
            else if (suite_tof_phase == 1U)
            {
                unsigned char fresh = FALSE;
                Cal_Halt_Brake();
                (void)VL53L0X_Poll_Distance_mm(&fresh);
                cal_accessed_i2c = TRUE;
                if (!fresh)
                {
                    (void)VL53L0X_Start_Range_Async();
                }
                suite_tof_phase = 2U;
                cal_sub_timer = 0;
            }
            else
            {
                unsigned char fresh = FALSE;
                unsigned int fwd_d;
                Cal_Halt_Brake();
                fwd_d = VL53L0X_Poll_Distance_mm(&fresh);
                cal_accessed_i2c = TRUE;
                if (fresh)
                {
                    if (vl53l0x_range_status == VL53L0X_RANGE_VALID &&
                        fwd_d >= 20U && fwd_d < SUITE_TOF_CLEARANCE_MIN_MM)
                    {
                        if (++suite_tof_blocked_hits >= 2U)
                        {
                            suite_blocked_abort = TRUE;
                            Save_Vehicle_Calibration_To_FRAM();
                            IoT_Request_Telemetry();
                            Display_Trigger_Backlight();
                            cal_sub_timer = 0;
                            cal_state = CAL_STATE_SUITE_DONE;
                            break;
                        }
                    }
                    else
                    {
                        cal_sub_timer = 0;
                        cal_state = CAL_STATE_SUITE_FAST_7CM_INIT;
                        break;
                    }
                }
                if (cal_sub_timer >= SUITE_TOF_CHECK_TIMEOUT_TICKS)
                {
                    cal_sub_timer = 0;
                    cal_state = CAL_STATE_SUITE_FAST_7CM_INIT;
                }
            }
            break;

        // Fast Speed: 7 cm Fwd & Rev (Open-Loop so motor mismatch is exposed)
        case CAL_STATE_SUITE_FAST_7CM_INIT:
            Cal_Suite_Init_Leg(SPEED_TIER_FAST, heading, CAL_STATE_SUITE_FAST_7CM_FWD);
            break;

        case CAL_STATE_SUITE_FAST_7CM_FWD:
            Cal_Suite_Step_Fwd(SPEED_TIER_FAST, 7, 200, heading, CAL_STATE_SUITE_FAST_7CM_PAUSE);
            break;

        case CAL_STATE_SUITE_FAST_7CM_PAUSE:
            Cal_Suite_Step_Pause(SPEED_TIER_FAST, heading, CAL_STATE_SUITE_FAST_7CM_REV);
            break;

        case CAL_STATE_SUITE_FAST_7CM_REV:
            if (Cal_Suite_Step_Rev(SPEED_TIER_FAST, 7, heading, &car_cal.trim_fast_left, &car_cal.trim_fast_right))
            {
                suite_sub_iter = 0;
                cal_state = CAL_STATE_SUITE_FAST_18CM_INIT;
            }
            break;

        // Fast Speed: 18 cm Fwd & Rev twice (Open-Loop)
        case CAL_STATE_SUITE_FAST_18CM_INIT:
            Cal_Suite_Init_Leg(SPEED_TIER_FAST, heading, CAL_STATE_SUITE_FAST_18CM_FWD);
            break;

        case CAL_STATE_SUITE_FAST_18CM_FWD:
            Cal_Suite_Step_Fwd(SPEED_TIER_FAST, 18, 400, heading, CAL_STATE_SUITE_FAST_18CM_PAUSE);
            break;

        case CAL_STATE_SUITE_FAST_18CM_PAUSE:
            Cal_Suite_Step_Pause(SPEED_TIER_FAST, heading, CAL_STATE_SUITE_FAST_18CM_REV);
            break;

        case CAL_STATE_SUITE_FAST_18CM_REV:
            if (Cal_Suite_Step_Rev(SPEED_TIER_FAST, 18, heading, &car_cal.trim_fast_left, &car_cal.trim_fast_right))
            {
                if (++suite_sub_iter < 2)
                {
                    cal_state = CAL_STATE_SUITE_FAST_18CM_INIT;
                }
                else
                {
                    suite_sub_iter = 0;
                    cal_state = CAL_STATE_SUITE_MED_18CM_INIT;
                }
            }
            break;

        // Medium Speed: 18 cm Fwd & Rev (Vmin-anchored SPEED_TIER_MED, Open-Loop)
        case CAL_STATE_SUITE_MED_18CM_INIT:
            Cal_Suite_Init_Leg(SPEED_TIER_MED, heading, CAL_STATE_SUITE_MED_18CM_FWD);
            break;

        case CAL_STATE_SUITE_MED_18CM_FWD:
            Cal_Suite_Step_Fwd(SPEED_TIER_MED, 18, 500, heading, CAL_STATE_SUITE_MED_18CM_PAUSE);
            break;

        case CAL_STATE_SUITE_MED_18CM_PAUSE:
            Cal_Suite_Step_Pause(SPEED_TIER_MED, heading, CAL_STATE_SUITE_MED_18CM_REV);
            break;

        case CAL_STATE_SUITE_MED_18CM_REV:
            if (Cal_Suite_Step_Rev(SPEED_TIER_MED, 18, heading, &car_cal.trim_med_left, &car_cal.trim_med_right))
            {
                if (++suite_sub_iter < 2)
                {
                    cal_state = CAL_STATE_SUITE_MED_18CM_INIT;
                }
                else
                {
                    suite_sub_iter = 0;
                    cal_state = CAL_STATE_SUITE_SLOW_18CM_INIT;
                }
            }
            break;

        // Slow Speed: 18 cm Fwd & Rev (Vmin-anchored SPEED_TIER_SLOW, never stalls)
        case CAL_STATE_SUITE_SLOW_18CM_INIT:
            Cal_Suite_Init_Leg(SPEED_TIER_SLOW, heading, CAL_STATE_SUITE_SLOW_18CM_FWD);
            break;

        case CAL_STATE_SUITE_SLOW_18CM_FWD:
            Cal_Suite_Step_Fwd(SPEED_TIER_SLOW, 18, 600, heading, CAL_STATE_SUITE_SLOW_18CM_PAUSE);
            break;

        case CAL_STATE_SUITE_SLOW_18CM_PAUSE:
            Cal_Suite_Step_Pause(SPEED_TIER_SLOW, heading, CAL_STATE_SUITE_SLOW_18CM_REV);
            break;

        case CAL_STATE_SUITE_SLOW_18CM_REV:
            if (Cal_Suite_Step_Rev(SPEED_TIER_SLOW, 18, heading, &car_cal.trim_slow_left, &car_cal.trim_slow_right))
            {
                if (++suite_sub_iter < 2)
                {
                    cal_state = CAL_STATE_SUITE_SLOW_18CM_INIT;
                }
                else
                {
                    car_cal.crawl_trim_left  = car_cal.trim_slow_left;
                    car_cal.crawl_trim_right = car_cal.trim_slow_right;
                    car_cal.pwm_trim_left    = car_cal.trim_med_left;
                    car_cal.pwm_trim_right   = car_cal.trim_med_right;
                    Save_Vehicle_Calibration_To_FRAM();
                    IoT_Request_Telemetry();
                    Display_Trigger_Backlight();
                    cal_sub_timer = 0;
                    cal_state = CAL_STATE_SUITE_DONE;
                }
            }
            break;

        case CAL_STATE_SUITE_DONE:
            All_Motors_Off();
            Set_DAC_Target(DAC_BRAKE_VALUE);
            if (cal_sub_timer >= 600)
            {
                cal_sub_timer = 0;
                cal_state = CAL_STATE_IDLE;
                display_changed = TRUE;
            }
            break;

        //----------------------------------------------------------------------
        // ToF Close-Stop Distance Calibration (3-Sample Median + Safety Buffer)
        //----------------------------------------------------------------------
        case CAL_STATE_TOF_STOP_CAL:
        {
            unsigned char fresh = FALSE;
            unsigned int raw_d;
            Cal_Halt_Brake();

            if (!vl53l0x_present && bat_voltage_hundredths >= BAT_MIN_ENABLE_HUNDREDTHS)
            {
                Init_VL53L0X();
                cal_accessed_i2c = TRUE;
            }
            if (!vl53l0x_present || cal_sub_timer >= TOF_STOP_CAL_TIMEOUT_TICKS)
            {
                tof_cal_ok = FALSE;
                IoT_Request_Telemetry();
                Display_Trigger_Backlight();
                cal_sub_timer = 0;
                cal_state = CAL_STATE_TOF_STOP_DONE;
                display_changed = TRUE;
                break;
            }

            raw_d = VL53L0X_Poll_Distance_mm(&fresh);
            cal_accessed_i2c = TRUE;
            if (!tof_cal_flushed)
            {
                if (!fresh)
                {
                    (void)VL53L0X_Start_Range_Async();
                }
                tof_cal_flushed = TRUE;
                break;
            }

            if (fresh && vl53l0x_range_status == VL53L0X_RANGE_VALID &&
                raw_d >= 20U && raw_d <= TOF_STOP_MAX_MM)
            {
                tof_cal_samples[tof_cal_count++] = raw_d;
                if (tof_cal_count >= TOF_STOP_CAL_SAMPLES)
                {
                    unsigned int a = tof_cal_samples[0];
                    unsigned int b = tof_cal_samples[1];
                    unsigned int c = tof_cal_samples[2];
                    unsigned int tmp;
                    int cal_mm;

                    if (a > b) { tmp = a; a = b; b = tmp; }
                    if (b > c) { tmp = b; b = c; c = tmp; }
                    if (a > b) { tmp = a; a = b; b = tmp; }

                    cal_mm = (int)b + car_cal.tof_offset_mm + (int)TOF_STOP_COAST_MARGIN_MM;
                    if (cal_mm < (int)TOF_STOP_MIN_MM) cal_mm = (int)TOF_STOP_MIN_MM;
                    if (cal_mm > (int)TOF_STOP_MAX_MM) cal_mm = (int)TOF_STOP_MAX_MM;

                    car_cal.tof_stop_mm = (unsigned int)cal_mm;
                    Save_Vehicle_Calibration_To_FRAM();
                    iot_tof_guard_enabled = TRUE;
                    tof_cal_ok = TRUE;
                    IoT_Request_Telemetry();
                    Display_Trigger_Backlight();
                    cal_sub_timer = 0;
                    cal_state = CAL_STATE_TOF_STOP_DONE;
                    display_changed = TRUE;
                }
            }
            break;
        }

        case CAL_STATE_TOF_STOP_DONE:
            Cal_Halt_Brake();
            if (cal_sub_timer >= TOF_STOP_DONE_HOLD_TICKS)
            {
                cal_sub_timer = 0;
                cal_state = CAL_STATE_IDLE;
                display_changed = TRUE;
            }
            break;


        default:
            cal_state = CAL_STATE_IDLE;
            break;
    }
}
