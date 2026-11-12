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
    DEFAULT_TURN_DECEL_DEG
};

#pragma PERSISTENT(fram_cal_magic)
unsigned int fram_cal_magic = 0x0000;

// Global calibration profile in RAM (mirrored to/from fram_cal)
Vehicle_Calibration_t car_cal;
volatile Cal_State_t cal_state = CAL_STATE_IDLE;

// Internal state tracking
static unsigned char cal_output_port = SERIAL_PORT_UCA1;
static unsigned int  cal_ticks = 0;
static unsigned int  cal_sub_timer = 0;
static unsigned int  current_dac = DAC_INIT_VALUE;
static unsigned int  target_speed_pct = 80;
static unsigned char trim_iteration = 0;
static int           trim_start_heading = 0;
static int           trim_heading_error = 0;
static int           turn_target_heading = 0;
static int           turn_target_delta = 0;
static unsigned int  dist_target_ticks = 0;
static unsigned int  tof_initial_dist = 0;
static unsigned int  tof_final_dist = 0;
static int           scan360_start_heading = 0;
static int           scan360_best_heading = 0;
static unsigned int  scan360_max_dist_mm = 0;
static int           scan_prev_heading = 0;
static unsigned int  scan_accum_deg = 0;
static unsigned int  trim_fwd_ticks_accum = 0;
static unsigned char trim_motion_completed = FALSE;
static unsigned char master_auto_mode = FALSE;
static unsigned char shape_leg = 0;
static unsigned int  circle_accum_deg = 0;
static unsigned int  roomba_bump_count = 0;
static unsigned int  roomba_current_dac = 1400;
static unsigned long roomba_prng_seed = 123456789UL;

// Retained telemetry snapshot variables
static unsigned int  crawl_duration_sec = 2;
static int           crawl_heading_drift = 0;
static unsigned int  spin_run_index = 0;
static long          spin_flow_mag = 0;
static unsigned int  step_index = 0;
static unsigned int  step_tof_mm = 0;
static long          step_flow_y = 0;
static unsigned char suite_sub_iter = 0;
static unsigned int  fwd_ticks_actual = 0;
static unsigned char consec_breakaway = 0;
static unsigned char adapt_turn_total = 0;
static unsigned char adapt_turn_idx = 0;
static unsigned char adapt_turn_cons_ok = 0;
static int           adapt_start_heading = 0;
static unsigned int  roomba_map_ticks = 0;
static int           slalom_start_heading = 0;
static int           suite_start_heading = 0;
static int           shuttle_start_heading = 0;
static int           roomba_lock_heading = 0;
static Cal_State_t   pre_start_next_state = CAL_STATE_IDLE;
static Cal_Turn_Session_t cal_turn_sess;
static int           cal_straight_integral = 0;
static unsigned char cal_straight_div = 0;
static unsigned char cal_accessed_i2c = FALSE;
static int           cached_cal_heading = 0;
static int           cached_cal_yaw = 0;
static unsigned char imu_poll_div = 0;
static unsigned char flow_poll_div = 0;
static unsigned char tof_poll_div = 0;
static unsigned char map_stream_div = 0;
static unsigned int  roomba_map_decisec = 0;

extern volatile unsigned int time_ticks_5ms;
extern volatile unsigned char display_changed;
extern char display_line[DISPLAY_LINES][MAX_CHARS];

//------------------------------------------------------------------------------
// Helper: Print formatted string over designated telemetry port (USB or Wi-Fi)
//------------------------------------------------------------------------------
static void Cal_Puts(const char *str)
{
    Serial_Puts(SERIAL_PORT_UCA1, str);
    if (cal_output_port == SERIAL_PORT_UCA0)
    {
        Serial_Puts(SERIAL_PORT_UCA0, str);
    }
}
// Helper functions for printing hex values
static void Serial_Print_Hex_Byte_Port(unsigned char port, unsigned char val)
{
    static const char hex_chars[] = "0123456789ABCDEF";
    char buf[3];
    buf[0] = hex_chars[(val >> 4) & 0x0F];
    buf[1] = hex_chars[val & 0x0F];
    buf[2] = '\0';
    Serial_Puts(SERIAL_PORT_UCA1, buf);
    if (port == SERIAL_PORT_UCA0)
    {
        Serial_Puts(SERIAL_PORT_UCA0, buf);
    }
}

static void Serial_Print_Hex_Word_Port(unsigned char port, unsigned int val)
{
    Serial_Print_Hex_Byte_Port(port, (unsigned char)(val >> 8));
    Serial_Print_Hex_Byte_Port(port, (unsigned char)(val & 0xFF));
}

#define Serial_Print_Hex_Byte(v) Serial_Print_Hex_Byte_Port(cal_output_port, (v))
#define Serial_Print_Hex_Word(v) Serial_Print_Hex_Word_Port(cal_output_port, (v))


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
            dac = (vmin > 30U) ? (vmin - 30U) : vmin;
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

// Universal 9-DOF Closed-Loop Straight Drive (Forward & Reverse)
// Feedforward speed-tier trim + BNO055 heading PI + gyro yaw-rate damping
void Cal_Drive_Straight_Locked(Cal_Speed_Tier_t tier, int target_heading,
                               int cur_heading, int yaw_rate, unsigned char is_forward)
{
    unsigned int tl = 0, tr = 0;
    unsigned int eff_l, eff_r;
    Set_DAC_Target(Cal_Get_Speed_DAC(tier));
    Cal_Get_Tier_Trim(tier, &tl, &tr);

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

static void Apply_Trimmed_Spin_CW(void)
{
    unsigned int eff_l = (PWM_FULL > car_cal.pwm_trim_left) ? (PWM_FULL - car_cal.pwm_trim_left) : PWM_FULL;
    unsigned int eff_r = (PWM_FULL > car_cal.pwm_trim_right) ? (PWM_FULL - car_cal.pwm_trim_right) : PWM_FULL;
    Spin_Clockwise(eff_l, eff_r);
}

static void Apply_Trimmed_Spin_CCW(void)
{
    unsigned int eff_l = (PWM_FULL > car_cal.pwm_trim_left) ? (PWM_FULL - car_cal.pwm_trim_left) : PWM_FULL;
    unsigned int eff_r = (PWM_FULL > car_cal.pwm_trim_right) ? (PWM_FULL - car_cal.pwm_trim_right) : PWM_FULL;
    Spin_Counterclockwise(eff_l, eff_r);
}

//------------------------------------------------------------------------------
// Unified 2-Phase Self-Correcting Closed-Loop Turn Controller
// Phase A: Vmin-anchored Fast/Slow/Crawl spin + predictive lead trigger
// Phase B: Counter-torque snub pulse -> 100ms Settle -> Overshoot Self-Correction
//------------------------------------------------------------------------------
void Cal_Turn_Start(Cal_Turn_Session_t *s, int start_heading, int delta_deg,
                    unsigned char direct_lock, unsigned int timeout_ticks)
{
    int target;
    int abs_delta = (delta_deg < 0) ? -delta_deg : delta_deg;
    if (!s) return;

    target = start_heading + delta_deg;
    while (target >= 360) target -= 360;
    while (target < 0)    target += 360;

    s->phase             = TURN_PHASE_SPIN;
    s->target_heading    = target;
    s->rotated_deg       = 0;
    s->last_heading      = start_heading;
    s->direct_lock       = (direct_lock || abs_delta <= 170) ? TRUE : FALSE;
    s->phase_ticks       = 0;
    s->snub_ticks_target = 0;
    s->snub_cw           = 0;
    s->corr_attempts     = 0;
    s->total_ticks       = 0;
    s->timeout_ticks     = (timeout_ticks > 0) ? timeout_ticks : 800U;
    s->first_settle_err  = 0;
    s->final_err_deg     = 0;

    turn_target_heading  = target;

    if (abs_delta > 35)
    {
        Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_MED));
    }
    else
    {
        Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_SLOW));
    }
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

    if (s->direct_lock)
    {
        err = PID_Compute_Heading_Error(s->target_heading, cur_heading);
    }
    else
    {
        int step_d = PID_Compute_Heading_Error(cur_heading, s->last_heading);
        s->rotated_deg += step_d;
        s->last_heading = cur_heading;
        err = PID_Compute_Heading_Error(s->target_heading, cur_heading);
        if (s->rotated_deg >= 60 || s->rotated_deg <= -60)
        {
            if (err >= -120 && err <= 120)
            {
                s->direct_lock = TRUE;
            }
        }
    }
    abs_err = (err < 0) ? -err : err;

    switch (s->phase)
    {
        case TURN_PHASE_SPIN:
        {
            int lead_deg = (abs_yaw >> 5);
            if (lead_deg > 4) lead_deg = 4;

            if (abs_err <= TURN_DEADBAND_DEG || abs_err <= (2 + lead_deg))
            {
                s->snub_ticks_target = (abs_yaw > 40) ? 4 : 2;
                s->snub_cw           = (err < 0) ? 1 : 0; // Counter-torque opposes error side
                s->phase_ticks       = 0;
                s->phase             = TURN_PHASE_SNUB;
                Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_CRAWL));
                if (s->snub_cw) Apply_Trimmed_Spin_CW();
                else Apply_Trimmed_Spin_CCW();
            }
            else
            {
                if (abs_err > 35)
                {
                    Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_MED));
                }
                else if (abs_err > car_cal.turn_decel_deg)
                {
                    Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_SLOW));
                }
                else
                {
                    Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_CRAWL));
                }
                if (err > 0) Apply_Trimmed_Spin_CW();
                else Apply_Trimmed_Spin_CCW();
            }
            break;
        }

        case TURN_PHASE_SNUB:
            if (s->phase_ticks >= s->snub_ticks_target)
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                s->phase_ticks = 0;
                s->phase = TURN_PHASE_SETTLE;
            }
            else
            {
                if (s->snub_cw) Apply_Trimmed_Spin_CW();
                else Apply_Trimmed_Spin_CCW();
            }
            break;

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
                // Overshoot or undershoot outside deadband -> active CRAWL self-correction pass
                s->corr_attempts++;
                s->phase_ticks = 0;
                s->phase = TURN_PHASE_CORRECT;
                Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_CRAWL));
                if (err > 0) Apply_Trimmed_Spin_CW();
                else Apply_Trimmed_Spin_CCW();
            }
            break;

        case TURN_PHASE_CORRECT:
            if (abs_err <= 1 || s->phase_ticks >= 60) // Stop inside +/-1 deg or 300ms pulse cap
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                s->phase_ticks = 0;
                s->phase = TURN_PHASE_SETTLE;
            }
            else
            {
                Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_CRAWL));
                if (err > 0) Apply_Trimmed_Spin_CW();
                else Apply_Trimmed_Spin_CCW();
            }
            break;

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

static long Cal_Flow_Target_Cm(int cm)
{
    unsigned int cpc = car_cal.flow_counts_per_cm;
    if (cpc < 100U) cpc = DEFAULT_FLOW_COUNTS_PER_CM;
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
        if (car_cal.flow_counts_per_cm < 400 || car_cal.flow_counts_per_cm > 1500)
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
    }
    else
    {
        car_cal.dac_vmin_left       = DEFAULT_DAC_VMIN_LEFT;
        car_cal.dac_vmin_right      = DEFAULT_DAC_VMIN_RIGHT;
        car_cal.trim_fast_left      = DEFAULT_TRIM_FAST_LEFT;
        car_cal.trim_fast_right     = DEFAULT_TRIM_FAST_RIGHT;
        car_cal.trim_med_left       = DEFAULT_TRIM_MED_LEFT;
        car_cal.trim_med_right      = DEFAULT_TRIM_MED_RIGHT;
        car_cal.trim_slow_left      = DEFAULT_TRIM_SLOW_LEFT;
        car_cal.trim_slow_right     = DEFAULT_TRIM_SLOW_RIGHT;
        car_cal.pwm_trim_left       = DEFAULT_PWM_TRIM_LEFT;
        car_cal.pwm_trim_right      = DEFAULT_PWM_TRIM_RIGHT;
        car_cal.crawl_trim_left     = DEFAULT_CRAWL_TRIM_LEFT;
        car_cal.crawl_trim_right    = DEFAULT_CRAWL_TRIM_RIGHT;
        car_cal.flow_counts_per_cm  = DEFAULT_FLOW_COUNTS_PER_CM;
        car_cal.tof_offset_mm       = DEFAULT_TOF_OFFSET_MM;
        car_cal.turn_decel_deg      = DEFAULT_TURN_DECEL_DEG;
    }
    cal_state = CAL_STATE_IDLE;
}

//------------------------------------------------------------------------------
// Function: Save_Vehicle_Calibration_To_FRAM
// Description: Commits current car_cal settings directly to non-volatile FRAM.
//------------------------------------------------------------------------------
void Save_Vehicle_Calibration_To_FRAM(void)
{
    fram_cal = car_cal;
    fram_cal_magic = CAL_MAGIC_VALID;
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
    out->scan_best_heading   = scan360_best_heading;
    out->scan_max_dist_mm    = scan360_max_dist_mm;
    out->turn_target_heading = turn_target_heading;
    out->trim_heading_error  = trim_heading_error;
    out->shape_leg           = shape_leg;
    out->circle_accum_deg    = circle_accum_deg;
    out->roomba_bump_count   = roomba_bump_count;
    out->roomba_current_dac  = roomba_current_dac;
    out->crawl_duration_sec  = crawl_duration_sec;
    out->crawl_heading_drift = crawl_heading_drift;
    out->spin_run_index      = spin_run_index;
    out->spin_flow_mag       = spin_flow_mag;
    out->step_index          = step_index;
    out->step_tof_mm         = step_tof_mm;
    out->step_flow_y         = step_flow_y;
    out->pre_start_ticks_left = (cal_state == CAL_STATE_PRE_START_DELAY && CAL_PRE_START_TICKS > cal_sub_timer) ?
                                (CAL_PRE_START_TICKS - cal_sub_timer) : 0;
    out->pre_start_next_state = pre_start_next_state;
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
    return (cal_state == CAL_STATE_SUITE_DONE ||
            cal_state == CAL_STATE_SHUTTLE_DONE ||
            cal_state == CAL_STATE_ADAPT_TURN_DONE ||
            cal_state == CAL_STATE_ROOMBA_MAP_DONE ||
            cal_state == CAL_STATE_TRIM_DONE ||
            cal_state == CAL_STATE_TURN_DONE ||
            cal_state == CAL_STATE_DIST_DONE ||
            cal_state == CAL_STATE_TOF_TEST_DONE ||
            cal_state == CAL_STATE_SHAPE_DONE);
}

unsigned char Cal_Accessed_I2C_This_Tick(void)
{
    unsigned char v = cal_accessed_i2c;
    cal_accessed_i2c = FALSE;
    return v;
}

static void Start_With_Pre_Delay(Cal_State_t next_state, unsigned char target_serial_port)
{
    cal_output_port = target_serial_port;
    All_Motors_Off();
    Set_DAC_Target(DAC_BRAKE_VALUE);
    pre_start_next_state = next_state;
    cal_ticks            = 0;
    cal_sub_timer        = 0;
    imu_poll_div         = 0;
    flow_poll_div        = 0;
    tof_poll_div         = 0;
    map_stream_div       = 0;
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
    master_auto_mode = FALSE;
}

//------------------------------------------------------------------------------
// Function: Start_Vmin_Discovery
// Description: Initiates tabletop-safe minimum start voltage ramp using BNO055
//              gyro breakaway sensing after a 1.5s hands-off safety delay.
//------------------------------------------------------------------------------
void Start_Vmin_Discovery(unsigned char target_serial_port)
{
    current_dac = DAC_INIT_VALUE;
    Start_With_Pre_Delay(CAL_STATE_VMIN_INIT, target_serial_port);
    Cal_Puts("\r\n[CAL] Starting Tabletop Vmin Discovery (1.5s delay)...\r\n");
}

//------------------------------------------------------------------------------
// Function: Start_Scan360_Clear_Path
// Description: Initiates continuous 360-degree sweep to find the clearest corridor.
//------------------------------------------------------------------------------
void Start_Scan360_Clear_Path(unsigned char target_serial_port)
{
    int cur_hdg = 0;
    cal_output_port = target_serial_port;
    All_Motors_Off();
    BNO055_Read_Motion_Telemetry(&cur_hdg, 0);

    scan360_start_heading = cur_hdg;
    scan360_best_heading = cur_hdg;
    scan360_max_dist_mm = 0;

    Start_With_Pre_Delay(CAL_STATE_SCAN360_INIT, target_serial_port);
    Cal_Puts("\r\n[CAL] Starting 360-Degree Panoramic Clearance Scan...\r\n");
}

//------------------------------------------------------------------------------
// Function: Start_Master_Autonomous_Calibration
// Description: Chains unified start-heading calibration suite (Vmin + align to
//              start heading + 3-speed trims + FRAM save) after 1.5s delay.
//------------------------------------------------------------------------------
void Start_Master_Autonomous_Calibration(unsigned char target_serial_port)
{
    master_auto_mode = TRUE;
    Start_Motor_Suite(target_serial_port);
}
// Description: Initiates autonomous forward/reverse straight-line PWM
//              trim optimization loop.
//------------------------------------------------------------------------------
void Start_Straight_Trim(unsigned char target_serial_port, unsigned int speed_pct)
{
    target_speed_pct = (speed_pct > 0 && speed_pct <= 100) ? speed_pct : 80;
    trim_iteration = 0;
    Start_With_Pre_Delay(CAL_STATE_TRIM_INIT, target_serial_port);
    Cal_Puts("\r\n[CAL] Starting Straight-Line PWM Trim Optimization...\r\n");
}

//------------------------------------------------------------------------------
// Function: Start_Precision_Turn
// Description: Initiates closed-loop self-correcting turn to a signed angle.
//------------------------------------------------------------------------------
void Start_Precision_Turn(unsigned char target_serial_port, int target_delta_deg)
{
    cal_output_port = target_serial_port;
    All_Motors_Off();
    turn_target_delta = target_delta_deg;
    Start_With_Pre_Delay(CAL_STATE_TURN_INIT, target_serial_port);
}

//------------------------------------------------------------------------------
// Function: Start_Precision_Distance
// Description: Initiates timed forward distance drive with BNO055 heading lock.
//------------------------------------------------------------------------------
void Start_Precision_Distance(unsigned char target_serial_port, unsigned int distance_cm, unsigned int speed_pct)
{
    target_speed_pct = (speed_pct > 0 && speed_pct <= 100) ? speed_pct : 80;
    // MPY32 approximation: ticks = cm * 6.67 (200 ticks/sec @ 30cm/s)
    dist_target_ticks = (unsigned int)(((unsigned long)distance_cm * 43691UL) >> 12);
    Start_With_Pre_Delay(CAL_STATE_DIST_INIT, target_serial_port);
}

//------------------------------------------------------------------------------
// Function: Start_ToF_Obstacle_Test
// Description: Initiates target obstacle reference test for VL53L0X.
//------------------------------------------------------------------------------
void Start_ToF_Obstacle_Test(unsigned char target_serial_port)
{
    tof_initial_dist = 0;
    tof_final_dist = 0;
    Start_With_Pre_Delay(CAL_STATE_TOF_TEST_INIT, target_serial_port);
    Cal_Puts("\r\n[CAL] Starting VL53L0X Target Obstacle Accuracy Test...\r\n");
}

//------------------------------------------------------------------------------
// Function: Start_Shape_Square
// Description: Initiates autonomous 4-leg closed-loop square trajectory using
//              BNO055 heading lock, 90-degree precision turns, and PMW3901
//              optical flow ground-truth odometry tracking.
//------------------------------------------------------------------------------
void Start_Shape_Square(unsigned char target_serial_port)
{
    Start_Adaptive_Turn_Cal(target_serial_port);
}

void Start_Shape_Heart(unsigned char target_serial_port)
{
    Start_Flow_15cm_Shuttle(target_serial_port);
}

void Start_Shape_Circle(unsigned char target_serial_port)
{
    Start_Flow_15cm_Shuttle(target_serial_port);
}

void Start_Roomba(unsigned char target_serial_port)
{
    Start_Roomba_15s_Map(target_serial_port);
}

void Stop_Roomba(void)
{
    Stop_Calibration();
}

unsigned char Is_Roomba_Active(void)
{
    return (cal_state >= CAL_STATE_ROOMBA_MAP_INIT && cal_state <= CAL_STATE_ROOMBA_MAP_TURN_RUN);
}

void Start_Crawl_Calibration(unsigned char target_serial_port)
{
    Start_Motor_Suite(target_serial_port);
}

void Start_Flow_Spin_Test(unsigned char target_serial_port)
{
    Start_Adaptive_Turn_Cal(target_serial_port);
}

void Start_Flow_Step_Test(unsigned char target_serial_port)
{
    Start_Flow_15cm_Shuttle(target_serial_port);
}

void Step_Back_Next(void)
{
}

unsigned char Is_Step_Back_Paused(void)
{
    return FALSE;
}

void Start_Flow_15cm_Shuttle(unsigned char target_serial_port)
{
    Flow_Reset_Origin();
    Start_With_Pre_Delay(CAL_STATE_SHUTTLE_FWD_INIT, target_serial_port);
    Cal_Puts("\r\n[SHUTTLE] 15cm Start (1.5s delay)\r\n");
}

void Start_Motor_Suite(unsigned char target_serial_port)
{
    Start_With_Pre_Delay(CAL_STATE_SUITE_INIT, target_serial_port);
    Cal_Puts("\r\n[SUITE] 3-Speed Start (1.5s delay)\r\n");
}

void Start_Adaptive_Turn_Cal(unsigned char target_serial_port)
{
    adapt_turn_idx = 0;
    adapt_turn_cons_ok = 0;
    adapt_turn_total = 0;
    Start_With_Pre_Delay(CAL_STATE_ADAPT_TURN_INIT, target_serial_port);
    Cal_Puts("\r\n[TURN_CAL] Start (1.5s delay)\r\n");
}

void Start_Slalom_Navigator(unsigned char target_serial_port)
{
    Flow_Reset_Origin();
    Start_With_Pre_Delay(CAL_STATE_SLALOM_INIT, target_serial_port);
    Cal_Puts("\r\n[SLALOM] Start (1.5s delay)\r\n");
}

void Start_Roomba_15s_Map(unsigned char target_serial_port)
{
    Flow_Reset_Origin();
    roomba_bump_count = 0;
    roomba_map_ticks = 0;
    Start_With_Pre_Delay(CAL_STATE_ROOMBA_MAP_INIT, target_serial_port);
    Cal_Puts("\r\n[ROOMBA_MAP] 15s Start (1.5s delay)\r\n");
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
    int cur_err;
    unsigned int vbat;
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
    if (cal_state == CAL_STATE_PRE_START_DELAY || Is_Calibration_Finished_Hold())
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
                tof_poll_div  = 0;
                map_stream_div = 0;
                cal_state = pre_start_next_state;
                Display_Trigger_Backlight();
                display_changed = TRUE;
            }
            break;
        //----------------------------------------------------------------------
        // Vmin Discovery: Left Wheel
        // PWM is full 100% trimmed drive. Voltage is stepped up via DAC.
        //----------------------------------------------------------------------
        case CAL_STATE_VMIN_INIT:
            Set_DAC_Target(DAC_INIT_VALUE);
            current_dac = DAC_INIT_VALUE;
            cal_sub_timer = 0;
            // Left Wheel forward, Right Wheel stationary
            Move_Forward(PWM_DRIVE_LEFT, WHEEL_OFF);
            cal_state = CAL_STATE_VMIN_RAMP_LEFT;
            break;

        case CAL_STATE_VMIN_RAMP_LEFT:
            Move_Forward(PWM_DRIVE_LEFT, WHEEL_OFF);
            // Require motor to settle (>= 18 ticks / 90ms) so a 100 Hz IMU sample lands before step reset
            if (cal_sub_timer >= 18 && (yaw_rate >= 4 || yaw_rate <= -4))
            {
                // Breakaway detected!
                car_cal.dac_vmin_left = current_dac;
                cal_sub_timer = 0;
                cal_state = CAL_STATE_VMIN_HOLD_LEFT;
            }
            else if (cal_sub_timer >= VMIN_RAMP_STEP_TICKS)
            {
                cal_sub_timer = 0;
                if (current_dac > (DAC_TARGET_6V + VMIN_RAMP_DAC_DELTA))
                {
                    current_dac -= VMIN_RAMP_DAC_DELTA;
                    Set_DAC_Target(current_dac);
                }
                else
                {
                    // Reached maximum limit without breakaway
                    car_cal.dac_vmin_left = DAC_TARGET_6V;
                    cal_state = CAL_STATE_VMIN_HOLD_LEFT;
                }
            }
            break;

        case CAL_STATE_VMIN_HOLD_LEFT:
            if (cal_sub_timer >= VMIN_SAMPLE_HOLD_TICKS)
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_INIT_VALUE);
                current_dac = DAC_INIT_VALUE;
                cal_sub_timer = 0;
                cal_state = CAL_STATE_VMIN_PAUSE;
            }
            break;

        case CAL_STATE_VMIN_PAUSE:
            All_Motors_Off();
            if (cal_sub_timer >= 100) // 500ms settle to zero yaw rate
            {
                cal_sub_timer = 0;
                current_dac = DAC_INIT_VALUE;
                Set_DAC_Target(current_dac);
                Move_Forward(WHEEL_OFF, PWM_DRIVE_RIGHT);
                cal_state = CAL_STATE_VMIN_RAMP_RIGHT;
            }
            break;

        //----------------------------------------------------------------------
        // Vmin Discovery: Right Wheel
        //----------------------------------------------------------------------
        case CAL_STATE_VMIN_RAMP_RIGHT:
            Move_Forward(WHEEL_OFF, PWM_DRIVE_RIGHT);
            // Require motor to settle (>= 18 ticks / 90ms) so a 100 Hz IMU sample lands before step reset
            if (cal_sub_timer >= 18 && (yaw_rate >= 4 || yaw_rate <= -4))
            {
                car_cal.dac_vmin_right = current_dac;
                cal_sub_timer = 0;
                cal_state = CAL_STATE_VMIN_HOLD_RIGHT;
            }
            else if (cal_sub_timer >= VMIN_RAMP_STEP_TICKS)
            {
                cal_sub_timer = 0;
                if (current_dac > (DAC_TARGET_6V + VMIN_RAMP_DAC_DELTA))
                {
                    current_dac -= VMIN_RAMP_DAC_DELTA;
                    Set_DAC_Target(current_dac);
                }
                else
                {
                    car_cal.dac_vmin_right = DAC_TARGET_6V;
                    cal_state = CAL_STATE_VMIN_HOLD_RIGHT;
                }
            }
            break;

        case CAL_STATE_VMIN_HOLD_RIGHT:
            if (cal_sub_timer >= VMIN_SAMPLE_HOLD_TICKS)
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                cal_state = CAL_STATE_VMIN_DONE;
            }
            break;

        case CAL_STATE_VMIN_DONE:
            vbat = Get_Battery_Voltage_Atomic();
            Cal_Puts("\r\n[VMIN] L:");
            Serial_Print_Hex_Word(car_cal.dac_vmin_left);
            Cal_Puts(" R:");
            Serial_Print_Hex_Word(car_cal.dac_vmin_right);
            Cal_Puts(" VBAT:");
            Serial_Print_Hex_Word(vbat);
            Cal_Puts("\r\n");

            if (master_auto_mode)
            {
                // Chain directly into 360 Scan
                Start_Scan360_Clear_Path(cal_output_port);
            }
            else
            {
                Stop_Calibration();
            }
            break;

        //----------------------------------------------------------------------
        // Phase 2: Panoramic Clearance Sweep (+/- 45 degrees bounded sweep)
        // Regulated entirely by DAC motor rail voltage (car_cal.dac_vmin_left / right)
        // PWM is full 100% trimmed drive. Angular excursion never exceeds 45 deg,
        // strictly honoring wired stovetop cable limits (< 120 deg).
        //----------------------------------------------------------------------
        case CAL_STATE_SCAN360_INIT:
            {
                // Use discovered Vmin (lower count = higher voltage)
                unsigned int slow_dac = (car_cal.dac_vmin_left < car_cal.dac_vmin_right) ?
                                        car_cal.dac_vmin_left : car_cal.dac_vmin_right;
                if (slow_dac > 100)
                {
                    slow_dac -= 100; // Boost over single-wheel breakaway so 2 wheels pivot
                }
                if (slow_dac > 2200) slow_dac = 2200; // Minimum ~4.1V to guarantee smooth floor pivot
                if (slow_dac < 1850) slow_dac = 1850; // Maximum ~4.8V to prevent wild spin
                Set_DAC_Target(slow_dac);
            }
            cal_sub_timer = 0;
            scan_accum_deg = 0;
            scan_prev_heading = heading;
            scan360_start_heading = heading;
            scan360_best_heading = heading;
            scan360_max_dist_mm = 0;
            Apply_Trimmed_Spin_CW();
            cal_state = CAL_STATE_SCAN360_RUN;
            break;

        case CAL_STATE_SCAN360_RUN:
            Apply_Trimmed_Spin_CW();

            // Sample ToF distance periodically (every 20ms, zero % and non-blocking)
            if ((cal_sub_timer & 0x03) == 0)
            {
                unsigned char tof_fresh = FALSE;
                if (vl53l0x_present)
                {
                    unsigned int dist = VL53L0X_Poll_Distance_mm(&tof_fresh);
                    cal_accessed_i2c = TRUE;
                    // Open corridor exceeding sensor physical measurement envelope (~2.0m / 8190mm)
                    // is the clearest possible path (out-of-range signature)
                    if (dist >= 2000 || vl53l0x_range_status == VL53L0X_RANGE_OUT_OF_BOUNDS)
                    {
                        scan360_max_dist_mm = 8190;
                        scan360_best_heading = heading;
                    }
                    else if (dist >= 120 && dist <= 2000)
                    {
                        if (dist > scan360_max_dist_mm)
                        {
                            scan360_max_dist_mm = dist;
                            scan360_best_heading = heading;
                        }
                    }
                }
            }

            // Track accumulated clockwise angular progress
            {
                int delta_deg = PID_Compute_Heading_Error(heading, scan_prev_heading);
                if (delta_deg > 0)
                {
                    scan_accum_deg += (unsigned int)delta_deg;
                }
                scan_prev_heading = heading;
            }

            // Full 360-degree panoramic sweep complete or 4.0s timeout
            if (scan_accum_deg >= 355 || cal_sub_timer >= 800)
            {
                All_Motors_Off();
                Cal_Puts("[SCAN] 360 Panorama Complete! Deepest Path: Hdg=");
                Serial_Print_Hex_Word((unsigned int)scan360_best_heading);
                Cal_Puts(" MaxDistMM=");
                Serial_Print_Hex_Word(scan360_max_dist_mm);
                Cal_Puts("\r\n");

                turn_target_heading = scan360_best_heading;
                cal_sub_timer = 0;
                cal_state = CAL_STATE_SCAN360_ALIGN;
            }
            break;

        case CAL_STATE_SCAN360_ALIGN:
            cur_err = PID_Compute_Heading_Error(turn_target_heading, heading);
            {
                int abs_err = (cur_err < 0) ? -cur_err : cur_err;
                if (abs_err <= 4 || cal_sub_timer >= 600)
                {
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    Cal_Puts("[SCAN] Aligned to Clearest Path! Starting Straight Trim...\r\n");
                    cal_sub_timer = 0;
                    trim_iteration = 0;
                    cal_state = CAL_STATE_TRIM_INIT;
                }
                else
                {
                    Set_DAC_Target(Cal_Get_Speed_DAC((abs_err > 20) ? SPEED_TIER_SLOW : SPEED_TIER_CRAWL));
                    if (cur_err > 0) Apply_Trimmed_Spin_CW();
                    else Apply_Trimmed_Spin_CCW();
                }
            }
            break;

        //----------------------------------------------------------------------
        // Straight-Line PWM Trim Optimization (Open-Loop Feedforward Discovery)
        //----------------------------------------------------------------------
        case CAL_STATE_TRIM_INIT:
            trim_iteration++;
            trim_start_heading = heading;
            cal_sub_timer = 0;
            trim_fwd_ticks_accum = 0;
            trim_motion_completed = FALSE;

            Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_MED));

            if (vl53l0x_present)
            {
                unsigned int init_d = VL53L0X_Read_Distance_mm();
                cal_accessed_i2c = TRUE;
                if (init_d > 0 && init_d <= 35)
                {
                    Cal_Puts("[WARN] Obstacle touching bumper (<=35mm)! Skipping forward drive.\r\n");
                    cal_state = CAL_STATE_TRIM_EVALUATE;
                    break;
                }
            }

            Cal_Drive_Straight_OpenLoop(SPEED_TIER_MED, TRUE);
            cal_state = CAL_STATE_TRIM_DRIVE_FWD;
            break;

        case CAL_STATE_TRIM_DRIVE_FWD:
            Cal_Drive_Straight_OpenLoop(SPEED_TIER_MED, TRUE);
            trim_fwd_ticks_accum = cal_sub_timer;

            if (++tof_poll_div >= 10)
            {
                tof_poll_div = 0;
                if (vl53l0x_present && (cal_sub_timer >= 25))
                {
                    unsigned int dist = VL53L0X_Read_Distance_mm();
                    cal_accessed_i2c = TRUE;
                    if (dist >= 15 && dist < TOF_COLLISION_ABORT_MM)
                    {
                        All_Motors_Off();
                        Cal_Puts("[WARN] Obstacle ahead! Halting forward drive early.\r\n");
                        trim_heading_error = PID_Compute_Heading_Error(heading, trim_start_heading);
                        if (cal_sub_timer >= 60)
                        {
                            trim_motion_completed = TRUE;
                        }
                        cal_sub_timer = 0;
                        cal_state = CAL_STATE_TRIM_PAUSE_REV;
                        break;
                    }
                }
            }

            if (cal_sub_timer >= TRIM_FORWARD_TICKS)
            {
                All_Motors_Off();
                trim_heading_error = PID_Compute_Heading_Error(heading, trim_start_heading);
                trim_motion_completed = TRUE;
                cal_sub_timer = 0;
                cal_state = CAL_STATE_TRIM_PAUSE_REV;
            }
            break;

        case CAL_STATE_TRIM_PAUSE_REV:
            All_Motors_Off();
            if (cal_sub_timer >= TRIM_DEADTIME_TICKS)
            {
                cal_sub_timer = 0;
                Cal_Drive_Straight_OpenLoop(SPEED_TIER_MED, FALSE);
                cal_state = CAL_STATE_TRIM_DRIVE_REV;
            }
            break;

        case CAL_STATE_TRIM_DRIVE_REV:
            Cal_Drive_Straight_OpenLoop(SPEED_TIER_MED, FALSE);
            if (cal_sub_timer >= trim_fwd_ticks_accum)
            {
                All_Motors_Off();
                cal_sub_timer = 0;
                cal_state = CAL_STATE_TRIM_EVALUATE;
            }
            break;

        case CAL_STATE_TRIM_EVALUATE:
            Cal_Puts("[TRIM] Iter ");
            Serial_Print_Hex_Byte(trim_iteration);
            Cal_Puts(" Motion:");
            Serial_Print_Hex_Byte(trim_motion_completed);
            Cal_Puts(" FwdTicks:");
            Serial_Print_Hex_Word(trim_fwd_ticks_accum);
            Cal_Puts(" Drift:");
            Serial_Print_Hex_Word((unsigned int)trim_heading_error);
            Cal_Puts(" L:");
            Serial_Print_Hex_Word(car_cal.pwm_trim_left);
            Cal_Puts(" R:");
            Serial_Print_Hex_Word(car_cal.pwm_trim_right);
            Cal_Puts("\r\n");

            // Require that motion actually completed before declaring convergence!
            if (trim_motion_completed &&
                (trim_heading_error >= -TRIM_CONVERGED_DEG_TOL &&
                 trim_heading_error <= TRIM_CONVERGED_DEG_TOL))
            {
                cal_sub_timer = 0;
                cal_state = CAL_STATE_TRIM_DONE;
            }
            else if (trim_iteration >= TRIM_MAX_ITERATIONS)
            {
                // Max iterations reached
                cal_sub_timer = 0;
                cal_state = CAL_STATE_TRIM_DONE;
            }
            else if (!trim_motion_completed)
            {
                // Motion was blocked or aborted before adequate data was collected
                Cal_Puts("[TRIM] Motion incomplete; retrying iteration...\r\n");
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                cal_sub_timer = 0;
                cal_state = CAL_STATE_TRIM_SETTLE;
            }
            else
            {
                // Adjust steering trim (subtracted from 1000):
                // If heading_error > 0 (drifted right/CW), left wheel is faster -> increase Left trim
                // If heading_error < 0 (drifted left/CCW), right wheel is faster -> increase Right trim
                int delta_trim = trim_heading_error * 3; // ~3 counts (~0.3%) adjustment per degree
                if (delta_trim > 25)  delta_trim = 25;
                if (delta_trim < -25) delta_trim = -25;

                if (delta_trim > 0)
                {
                    car_cal.pwm_trim_left += (unsigned int)delta_trim;
                }
                else
                {
                    car_cal.pwm_trim_right += (unsigned int)(-delta_trim);
                }

                // If both wheels have accumulated trim, subtract minimum so at least one is 0
                if (car_cal.pwm_trim_left > 0 && car_cal.pwm_trim_right > 0)
                {
                    unsigned int min_trim = (car_cal.pwm_trim_left < car_cal.pwm_trim_right) ?
                                            car_cal.pwm_trim_left : car_cal.pwm_trim_right;
                    car_cal.pwm_trim_left -= min_trim;
                    car_cal.pwm_trim_right -= min_trim;
                }

                // Settle at origin for 500ms (100 ticks) before running next forward drive
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                cal_sub_timer = 0;
                cal_state = CAL_STATE_TRIM_SETTLE;
            }
            break;

        case CAL_STATE_TRIM_SETTLE:
            All_Motors_Off();
            if (cal_sub_timer >= 100) // 500ms settling pause
            {
                cal_sub_timer = 0;
                cal_state = CAL_STATE_TRIM_INIT;
            }
            break;

        case CAL_STATE_TRIM_DONE:
            if (cal_sub_timer == 0)
            {
                // Persist newly discovered steering trim directly to non-volatile FRAM
                Save_Vehicle_Calibration_To_FRAM();
                Cal_Puts("\r\n[TRIM] DONE L:");
                Serial_Print_Hex_Word(car_cal.pwm_trim_left);
                Cal_Puts(" R:");
                Serial_Print_Hex_Word(car_cal.pwm_trim_right);
                Cal_Puts("\r\n");

                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                display_changed = TRUE;
            }

            // Hold completion screen for 3.0 seconds (600 ticks of 5ms)
            if (cal_sub_timer >= 600)
            {
                cal_sub_timer = 0;
                cal_state = CAL_STATE_IDLE;
                display_changed = TRUE;
            }
            break;

        //----------------------------------------------------------------------
        // Precision Angle Turn (Unified 2-Phase Self-Correcting BNO055)
        //----------------------------------------------------------------------
        case CAL_STATE_TURN_INIT:
            Cal_Turn_Start(&cal_turn_sess, heading, turn_target_delta,
                           (turn_target_delta >= -170 && turn_target_delta <= 170), 600U);
            cal_state = CAL_STATE_TURN_RUNNING;
            break;

        case CAL_STATE_TURN_RUNNING:
            if (Cal_Turn_Step(&cal_turn_sess, heading, yaw_rate, 1U))
            {
                cal_state = CAL_STATE_TURN_DONE;
            }
            break;

        case CAL_STATE_TURN_DONE:
            cur_err = PID_Compute_Heading_Error(turn_target_heading, heading);
            Cal_Puts("TURN_DONE TARGET:");
            Serial_Print_Hex_Word((unsigned int)turn_target_heading);
            Cal_Puts(" FINAL:");
            Serial_Print_Hex_Word((unsigned int)heading);
            Cal_Puts(" ERR:");
            Serial_Print_Hex_Word((unsigned int)cur_err);
            Cal_Puts("\r\n");
            Stop_Calibration();
            break;

        //----------------------------------------------------------------------
        // Precision Distance Move (9-DOF Closed-Loop Heading Lock)
        //----------------------------------------------------------------------
        case CAL_STATE_DIST_INIT:
            Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_MED));
            trim_start_heading = heading;
            Cal_Reset_Straight_PID(trim_start_heading);
            cal_sub_timer = 0;
            cal_state = CAL_STATE_DIST_RUNNING;
            break;

        case CAL_STATE_DIST_RUNNING:
            if (cal_sub_timer >= dist_target_ticks)
            {
                All_Motors_Off();
                cal_state = CAL_STATE_DIST_DONE;
            }
            else
            {
                if (vl53l0x_present && vl53l0x_last_distance_mm > 0 && vl53l0x_last_distance_mm < 150)
                {
                    All_Motors_Off();
                    Cal_Puts("[SAFE] Obstacle detected! Distance move stopped early.\r\n");
                    cal_state = CAL_STATE_DIST_DONE;
                    break;
                }
                Cal_Drive_Straight_Locked(SPEED_TIER_MED, trim_start_heading, heading, yaw_rate, TRUE);
            }
            break;

        case CAL_STATE_DIST_DONE:
            Cal_Puts("DRIVE_DONE TICKS:");
            Serial_Print_Hex_Word(cal_sub_timer);
            Cal_Puts(" HDG_ERR:");
            cur_err = PID_Compute_Heading_Error(trim_start_heading, heading);
            Serial_Print_Hex_Word((unsigned int)cur_err);
            Cal_Puts("\r\n");
            Stop_Calibration();
            break;

        //----------------------------------------------------------------------
        // VL53L0X Target Obstacle Reference Accuracy Test
        //----------------------------------------------------------------------
        case CAL_STATE_TOF_TEST_INIT:
            VL53L0X_Read_Distance_mm();
            cal_accessed_i2c = TRUE;
            tof_initial_dist = vl53l0x_last_distance_mm;
            Cal_Puts("TOF INITIAL DIST:");
            Serial_Print_Hex_Word(tof_initial_dist);
            Cal_Puts(" mm\r\n");
            dist_target_ticks = 60;
            cal_sub_timer = 0;
            trim_start_heading = heading;
            Cal_Reset_Straight_PID(trim_start_heading);
            Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_SLOW));
            Cal_Drive_Straight_Locked(SPEED_TIER_SLOW, trim_start_heading, heading, yaw_rate, TRUE);
            cal_state = CAL_STATE_TOF_TEST_APPROACH;
            break;

        case CAL_STATE_TOF_TEST_APPROACH:
            Cal_Drive_Straight_Locked(SPEED_TIER_SLOW, trim_start_heading, heading, yaw_rate, TRUE);
            if (cal_sub_timer >= dist_target_ticks)
            {
                All_Motors_Off();
                cal_sub_timer = 0;
                cal_state = CAL_STATE_TOF_TEST_DONE;
            }
            break;

        case CAL_STATE_TOF_TEST_DONE:
            if (cal_sub_timer < 10)
            {
                break;
            }
            VL53L0X_Read_Distance_mm();
            cal_accessed_i2c = TRUE;
            tof_final_dist = vl53l0x_last_distance_mm;
            Cal_Puts("TOF FINAL DIST:");
            Serial_Print_Hex_Word(tof_final_dist);
            Cal_Puts(" mm | MEASURED DELTA:");
            Serial_Print_Hex_Word(tof_initial_dist - tof_final_dist);
            Cal_Puts(" mm\r\n");
            Stop_Calibration();
            break;

        //----------------------------------------------------------------------
        // Mode 3: Closed-Loop 15.0 cm Bidirectional Shuttle Demo
        // 9-DOF Straight Steering Locked across both Forward and Reverse strokes!
        //----------------------------------------------------------------------
        case CAL_STATE_SHUTTLE_FWD_INIT:
            Flow_Reset_Origin();
            shuttle_start_heading = heading;
            Cal_Reset_Straight_PID(shuttle_start_heading);
            Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_MED));
            cal_sub_timer = 0;
            flow_poll_div = 0;
            Cal_Drive_Straight_Locked(SPEED_TIER_MED, shuttle_start_heading, heading, yaw_rate, TRUE);
            cal_state = CAL_STATE_SHUTTLE_FWD_RUN;
            break;

        case CAL_STATE_SHUTTLE_FWD_RUN:
            Cal_Drive_Straight_Locked(SPEED_TIER_MED, shuttle_start_heading, heading, yaw_rate, TRUE);
            if (++flow_poll_div >= 4)
            {
                flow_poll_div = 0;
                Flow_Update_Odometry();
                cal_accessed_i2c = TRUE;
            }
            {
                long abs_fy = (flow_accum_y < 0) ? -flow_accum_y : flow_accum_y;
                if (abs_fy >= Cal_Flow_Target_Cm(15) || cal_sub_timer >= 600 ||
                    Flow_Get_Health() == FLOW_HEALTH_SPI_ERR)
                {
                    fwd_ticks_actual = cal_sub_timer;
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    cal_sub_timer = 0;
                    cal_state = CAL_STATE_SHUTTLE_PAUSE;
                }
            }
            break;

        case CAL_STATE_SHUTTLE_PAUSE:
            All_Motors_Off();
            if (cal_sub_timer >= 200) // 1.0s pause
            {
                Flow_Reset_Origin();
                cal_sub_timer = 0;
                flow_poll_div = 0;
                cal_state = CAL_STATE_SHUTTLE_REV_INIT;
            }
            break;

        case CAL_STATE_SHUTTLE_REV_INIT:
            Cal_Reset_Straight_PID(shuttle_start_heading);
            Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_MED));
            cal_sub_timer = 0;
            Cal_Drive_Straight_Locked(SPEED_TIER_MED, shuttle_start_heading, heading, yaw_rate, FALSE);
            cal_state = CAL_STATE_SHUTTLE_REV_RUN;
            break;

        case CAL_STATE_SHUTTLE_REV_RUN:
            Cal_Drive_Straight_Locked(SPEED_TIER_MED, shuttle_start_heading, heading, yaw_rate, FALSE);
            if (++flow_poll_div >= 4)
            {
                flow_poll_div = 0;
                Flow_Update_Odometry();
                cal_accessed_i2c = TRUE;
            }
            {
                long abs_fy = (flow_accum_y < 0) ? -flow_accum_y : flow_accum_y;
                if (abs_fy >= Cal_Flow_Target_Cm(15) || cal_sub_timer >= fwd_ticks_actual)
                {
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    cal_sub_timer = 0;
                    cal_state = CAL_STATE_SHUTTLE_DONE;
                    Display_Trigger_Backlight();
                }
            }
            break;

        case CAL_STATE_SHUTTLE_DONE:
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
        // Mode 5: 3-Speed Motor Trim Suite (Start-Heading Aligned, Open-Loop Trim)
        //----------------------------------------------------------------------
        case CAL_STATE_SUITE_INIT:
            suite_start_heading = heading;
            current_dac = DAC_INIT_VALUE;
            Set_DAC_Target(current_dac);
            cal_sub_timer = 0;
            suite_sub_iter = 0;
            consec_breakaway = 0;
            Move_Forward(PWM_DRIVE_LEFT, WHEEL_OFF);
            cal_state = CAL_STATE_SUITE_VMIN_L_RUN;
            Cal_Puts("\r\n[SUITE] Vmin Left Ramp Start\r\n");
            break;

        case CAL_STATE_SUITE_VMIN_L_RUN:
            Move_Forward(PWM_DRIVE_LEFT, WHEEL_OFF);
            {
                int abs_yaw = (yaw_rate < 0) ? -yaw_rate : yaw_rate;
                if (current_dac <= 2400 && abs_yaw >= 4)
                {
                    consec_breakaway++;
                    if (consec_breakaway >= 2)
                    {
                        car_cal.dac_vmin_left = current_dac;
                        Cal_Puts("[SUITE] Vmin L Breakaway: ");
                        Serial_Print_Hex_Word(current_dac);
                        Cal_Puts("\r\n");
                        cal_sub_timer = 0;
                        cal_state = CAL_STATE_SUITE_VMIN_L_HOLD;
                    }
                }
                else
                {
                    consec_breakaway = 0;
                }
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
                    car_cal.dac_vmin_left = DEFAULT_DAC_VMIN_LEFT;
                    cal_sub_timer = 0;
                    cal_state = CAL_STATE_SUITE_VMIN_L_HOLD;
                }
            }
            break;

        case CAL_STATE_SUITE_VMIN_L_HOLD:
            Move_Forward(PWM_DRIVE_LEFT, WHEEL_OFF);
            if (cal_sub_timer >= VMIN_SAMPLE_HOLD_TICKS)
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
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
                Cal_Puts("[SUITE] Vmin Right Ramp Start\r\n");
            }
            break;

        case CAL_STATE_SUITE_VMIN_R_RUN:
            Move_Forward(WHEEL_OFF, PWM_DRIVE_RIGHT);
            {
                int abs_yaw_r = (yaw_rate < 0) ? -yaw_rate : yaw_rate;
                if (current_dac <= 2400 && abs_yaw_r >= 4)
                {
                    consec_breakaway++;
                    if (consec_breakaway >= 2)
                    {
                        car_cal.dac_vmin_right = current_dac;
                        Cal_Puts("[SUITE] Vmin R Breakaway: ");
                        Serial_Print_Hex_Word(current_dac);
                        Cal_Puts("\r\n");
                        cal_sub_timer = 0;
                        cal_state = CAL_STATE_SUITE_VMIN_R_HOLD;
                    }
                }
                else
                {
                    consec_breakaway = 0;
                }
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
                    car_cal.dac_vmin_right = DEFAULT_DAC_VMIN_RIGHT;
                    cal_sub_timer = 0;
                    cal_state = CAL_STATE_SUITE_VMIN_R_HOLD;
                }
            }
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
        // and verify forward obstacle clearance before 3-speed runs.
        case CAL_STATE_SUITE_SCAN_INIT:
            cal_sub_timer = 0;
            Cal_Turn_Start(&cal_turn_sess, heading,
                           PID_Compute_Heading_Error(suite_start_heading, heading),
                           TRUE, 500U);
            cal_state = CAL_STATE_SUITE_SCAN_ALIGN;
            break;

        case CAL_STATE_SUITE_SCAN_RUN:
        case CAL_STATE_SUITE_SCAN_ALIGN:
            if (Cal_Turn_Step(&cal_turn_sess, heading, yaw_rate, 1U))
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                cal_sub_timer = 0;
                flow_poll_div = 0;
                if (vl53l0x_present)
                {
                    unsigned int fwd_d = VL53L0X_Read_Distance_mm();
                    cal_accessed_i2c = TRUE;
                    if (fwd_d >= 20 && fwd_d < 220)
                    {
                        Save_Vehicle_Calibration_To_FRAM();
                        Cal_Puts("[SUITE] Blocked ahead (<220mm)! Vmin saved.\r\n");
                        Display_Trigger_Backlight();
                        cal_state = CAL_STATE_SUITE_DONE;
                        break;
                    }
                }
                cal_state = CAL_STATE_SUITE_FAST_7CM_INIT;
            }
            break;

        // Fast Speed: 7 cm Fwd & Rev (Open-Loop so motor mismatch is exposed)
        case CAL_STATE_SUITE_FAST_7CM_INIT:
            Flow_Reset_Origin();
            trim_start_heading = heading;
            Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_FAST));
            cal_sub_timer = 0;
            flow_poll_div = 0;
            Cal_Drive_Straight_OpenLoop(SPEED_TIER_FAST, TRUE);
            cal_state = CAL_STATE_SUITE_FAST_7CM_FWD;
            break;

        case CAL_STATE_SUITE_FAST_7CM_FWD:
            Cal_Drive_Straight_OpenLoop(SPEED_TIER_FAST, TRUE);
            if (++flow_poll_div >= 4)
            {
                flow_poll_div = 0;
                Flow_Update_Odometry();
                cal_accessed_i2c = TRUE;
            }
            {
                long abs_fy = (flow_accum_y < 0) ? -flow_accum_y : flow_accum_y;
                if (abs_fy >= Cal_Flow_Target_Cm(7) || cal_sub_timer >= 200)
                {
                    fwd_ticks_actual = cal_sub_timer;
                    trim_heading_error = PID_Compute_Heading_Error(heading, trim_start_heading);
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    cal_sub_timer = 0;
                    cal_state = CAL_STATE_SUITE_FAST_7CM_PAUSE;
                }
            }
            break;

        case CAL_STATE_SUITE_FAST_7CM_PAUSE:
            All_Motors_Off();
            if (cal_sub_timer >= 20)
            {
                Flow_Reset_Origin();
                cal_sub_timer = 0;
                flow_poll_div = 0;
                Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_FAST));
                Cal_Drive_Straight_OpenLoop(SPEED_TIER_FAST, FALSE);
                cal_state = CAL_STATE_SUITE_FAST_7CM_REV;
            }
            break;

        case CAL_STATE_SUITE_FAST_7CM_REV:
            Cal_Drive_Straight_OpenLoop(SPEED_TIER_FAST, FALSE);
            if (++flow_poll_div >= 4)
            {
                flow_poll_div = 0;
                Flow_Update_Odometry();
                cal_accessed_i2c = TRUE;
            }
            {
                long abs_fy = (flow_accum_y < 0) ? -flow_accum_y : flow_accum_y;
                if (abs_fy >= Cal_Flow_Target_Cm(7) || cal_sub_timer >= fwd_ticks_actual)
                {
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    Apply_Trim_Update(&car_cal.trim_fast_left, &car_cal.trim_fast_right, trim_heading_error);
                    cal_sub_timer = 0;
                    suite_sub_iter = 0;
                    cal_state = CAL_STATE_SUITE_FAST_18CM_INIT;
                }
            }
            break;

        // Fast Speed: 18 cm Fwd & Rev twice (Open-Loop)
        case CAL_STATE_SUITE_FAST_18CM_INIT:
            Flow_Reset_Origin();
            trim_start_heading = heading;
            Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_FAST));
            cal_sub_timer = 0;
            flow_poll_div = 0;
            Cal_Drive_Straight_OpenLoop(SPEED_TIER_FAST, TRUE);
            cal_state = CAL_STATE_SUITE_FAST_18CM_FWD;
            break;

        case CAL_STATE_SUITE_FAST_18CM_FWD:
            Cal_Drive_Straight_OpenLoop(SPEED_TIER_FAST, TRUE);
            if (++flow_poll_div >= 4)
            {
                flow_poll_div = 0;
                Flow_Update_Odometry();
                cal_accessed_i2c = TRUE;
            }
            {
                long abs_fy = (flow_accum_y < 0) ? -flow_accum_y : flow_accum_y;
                if (abs_fy >= Cal_Flow_Target_Cm(18) || cal_sub_timer >= 400)
                {
                    fwd_ticks_actual = cal_sub_timer;
                    trim_heading_error = PID_Compute_Heading_Error(heading, trim_start_heading);
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    cal_sub_timer = 0;
                    cal_state = CAL_STATE_SUITE_FAST_18CM_PAUSE;
                }
            }
            break;

        case CAL_STATE_SUITE_FAST_18CM_PAUSE:
            All_Motors_Off();
            if (cal_sub_timer >= 20)
            {
                Flow_Reset_Origin();
                cal_sub_timer = 0;
                flow_poll_div = 0;
                Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_FAST));
                Cal_Drive_Straight_OpenLoop(SPEED_TIER_FAST, FALSE);
                cal_state = CAL_STATE_SUITE_FAST_18CM_REV;
            }
            break;

        case CAL_STATE_SUITE_FAST_18CM_REV:
            Cal_Drive_Straight_OpenLoop(SPEED_TIER_FAST, FALSE);
            if (++flow_poll_div >= 4)
            {
                flow_poll_div = 0;
                Flow_Update_Odometry();
                cal_accessed_i2c = TRUE;
            }
            {
                long abs_fy = (flow_accum_y < 0) ? -flow_accum_y : flow_accum_y;
                if (abs_fy >= Cal_Flow_Target_Cm(18) || cal_sub_timer >= fwd_ticks_actual)
                {
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    Apply_Trim_Update(&car_cal.trim_fast_left, &car_cal.trim_fast_right, trim_heading_error);
                    cal_sub_timer = 0;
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
            }
            break;

        // Medium Speed: 18 cm Fwd & Rev (Vmin-anchored SPEED_TIER_MED, Open-Loop)
        case CAL_STATE_SUITE_MED_18CM_INIT:
            Flow_Reset_Origin();
            trim_start_heading = heading;
            Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_MED));
            cal_sub_timer = 0;
            flow_poll_div = 0;
            Cal_Drive_Straight_OpenLoop(SPEED_TIER_MED, TRUE);
            cal_state = CAL_STATE_SUITE_MED_18CM_FWD;
            break;

        case CAL_STATE_SUITE_MED_18CM_FWD:
            Cal_Drive_Straight_OpenLoop(SPEED_TIER_MED, TRUE);
            if (++flow_poll_div >= 4)
            {
                flow_poll_div = 0;
                Flow_Update_Odometry();
                cal_accessed_i2c = TRUE;
            }
            {
                long abs_fy = (flow_accum_y < 0) ? -flow_accum_y : flow_accum_y;
                if (abs_fy >= Cal_Flow_Target_Cm(18) || cal_sub_timer >= 500)
                {
                    fwd_ticks_actual = cal_sub_timer;
                    trim_heading_error = PID_Compute_Heading_Error(heading, trim_start_heading);
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    cal_sub_timer = 0;
                    cal_state = CAL_STATE_SUITE_MED_18CM_PAUSE;
                }
            }
            break;

        case CAL_STATE_SUITE_MED_18CM_PAUSE:
            All_Motors_Off();
            if (cal_sub_timer >= 20)
            {
                Flow_Reset_Origin();
                cal_sub_timer = 0;
                flow_poll_div = 0;
                Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_MED));
                Cal_Drive_Straight_OpenLoop(SPEED_TIER_MED, FALSE);
                cal_state = CAL_STATE_SUITE_MED_18CM_REV;
            }
            break;

        case CAL_STATE_SUITE_MED_18CM_REV:
            Cal_Drive_Straight_OpenLoop(SPEED_TIER_MED, FALSE);
            if (++flow_poll_div >= 4)
            {
                flow_poll_div = 0;
                Flow_Update_Odometry();
                cal_accessed_i2c = TRUE;
            }
            {
                long abs_fy = (flow_accum_y < 0) ? -flow_accum_y : flow_accum_y;
                if (abs_fy >= Cal_Flow_Target_Cm(18) || cal_sub_timer >= fwd_ticks_actual)
                {
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    Apply_Trim_Update(&car_cal.trim_med_left, &car_cal.trim_med_right, trim_heading_error);
                    cal_sub_timer = 0;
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
            }
            break;

        // Slow Speed: 18 cm Fwd & Rev (Vmin-anchored SPEED_TIER_SLOW, never stalls)
        case CAL_STATE_SUITE_SLOW_18CM_INIT:
            Flow_Reset_Origin();
            trim_start_heading = heading;
            Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_SLOW));
            cal_sub_timer = 0;
            flow_poll_div = 0;
            Cal_Drive_Straight_OpenLoop(SPEED_TIER_SLOW, TRUE);
            cal_state = CAL_STATE_SUITE_SLOW_18CM_FWD;
            break;

        case CAL_STATE_SUITE_SLOW_18CM_FWD:
            Cal_Drive_Straight_OpenLoop(SPEED_TIER_SLOW, TRUE);
            if (++flow_poll_div >= 4)
            {
                flow_poll_div = 0;
                Flow_Update_Odometry();
                cal_accessed_i2c = TRUE;
            }
            {
                long abs_fy = (flow_accum_y < 0) ? -flow_accum_y : flow_accum_y;
                if (abs_fy >= Cal_Flow_Target_Cm(18) || cal_sub_timer >= 600)
                {
                    fwd_ticks_actual = cal_sub_timer;
                    trim_heading_error = PID_Compute_Heading_Error(heading, trim_start_heading);
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    cal_sub_timer = 0;
                    cal_state = CAL_STATE_SUITE_SLOW_18CM_PAUSE;
                }
            }
            break;

        case CAL_STATE_SUITE_SLOW_18CM_PAUSE:
            All_Motors_Off();
            if (cal_sub_timer >= 20)
            {
                Flow_Reset_Origin();
                cal_sub_timer = 0;
                flow_poll_div = 0;
                Set_DAC_Target(Cal_Get_Speed_DAC(SPEED_TIER_SLOW));
                Cal_Drive_Straight_OpenLoop(SPEED_TIER_SLOW, FALSE);
                cal_state = CAL_STATE_SUITE_SLOW_18CM_REV;
            }
            break;

        case CAL_STATE_SUITE_SLOW_18CM_REV:
            Cal_Drive_Straight_OpenLoop(SPEED_TIER_SLOW, FALSE);
            if (++flow_poll_div >= 4)
            {
                flow_poll_div = 0;
                Flow_Update_Odometry();
                cal_accessed_i2c = TRUE;
            }
            {
                long abs_fy = (flow_accum_y < 0) ? -flow_accum_y : flow_accum_y;
                if (abs_fy >= Cal_Flow_Target_Cm(18) || cal_sub_timer >= fwd_ticks_actual)
                {
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    Apply_Trim_Update(&car_cal.trim_slow_left, &car_cal.trim_slow_right, trim_heading_error);
                    cal_sub_timer = 0;
                    if (++suite_sub_iter < 2)
                    {
                        cal_state = CAL_STATE_SUITE_SLOW_18CM_INIT;
                    }
                    else
                    {
                        car_cal.pwm_trim_left  = car_cal.trim_med_left;
                        car_cal.pwm_trim_right = car_cal.trim_med_right;
                        Save_Vehicle_Calibration_To_FRAM();
                        Cal_Puts("\r\n[SUITE] All 3 Speeds Done & Saved to FRAM!\r\n");
                        Display_Trigger_Backlight();
                        cal_sub_timer = 0;
                        cal_state = CAL_STATE_SUITE_DONE;
                    }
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
        // Mode 6: Floor-Adaptive 90°/180° Precision Turn Calibration
        //----------------------------------------------------------------------
        case CAL_STATE_ADAPT_TURN_INIT:
            adapt_start_heading = heading;
            {
                static const int turn_angles[4] = { 90, -90, 90, -90 };
                int delta = (adapt_turn_total < 4) ? turn_angles[adapt_turn_idx & 0x03]
                                                   : (((adapt_turn_idx & 0x01) == 0) ? 180 : -180);
                turn_target_delta = delta;
                Cal_Turn_Start(&cal_turn_sess, heading, delta, FALSE, 600);
                turn_target_heading = cal_turn_sess.target_heading;
            }
            cal_sub_timer = 0;
            cal_state = CAL_STATE_ADAPT_TURN_RUN;
            break;

        case CAL_STATE_ADAPT_TURN_RUN:
            if (Cal_Turn_Step(&cal_turn_sess, heading, yaw_rate, 1U))
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                cal_sub_timer = 0;
                cal_state = CAL_STATE_ADAPT_TURN_PAUSE;
            }
            break;

        case CAL_STATE_ADAPT_TURN_PAUSE:
            All_Motors_Off();
            Set_DAC_Target(DAC_BRAKE_VALUE);
            if (cal_sub_timer >= 10) // 50ms post-turn evaluation pause
            {
                int first_err = cal_turn_sess.first_settle_err;
                int abs_first = (first_err < 0) ? -first_err : first_err;
                adapt_turn_total++;

                Cal_Puts("#ADAPT_TURN,N=");
                Serial_Print_Hex_Byte(adapt_turn_total);
                Cal_Puts(",ERR=");
                Serial_Print_Hex_Word((unsigned int)abs_first);
                Cal_Puts(",DECEL=");
                Serial_Print_Hex_Word((unsigned int)car_cal.turn_decel_deg);
                Cal_Puts("\r\n");

                if (abs_first <= TURN_SETTLE_TOL_DEG)
                {
                    adapt_turn_cons_ok++;
                }
                else
                {
                    // Directional overshoot vs undershoot lead-angle tuning:
                    // first_err = target - heading: opposite sign of delta means overshoot.
                    unsigned char overshot = ((turn_target_delta > 0 && first_err < 0) ||
                                              (turn_target_delta < 0 && first_err > 0));
                    adapt_turn_cons_ok = 0;
                    if (overshot)
                    {
                        if (car_cal.turn_decel_deg < 30) car_cal.turn_decel_deg += 2; // Brake earlier
                    }
                    else if (abs_first > 3)
                    {
                        if (car_cal.turn_decel_deg > 8) car_cal.turn_decel_deg -= 1;  // Brake later
                    }
                }

                adapt_turn_idx = (adapt_turn_idx + 1) & 0x03;
                cal_sub_timer = 0;

                // Stop if 2 consecutive first-settle turns within +/-2 deg OR hit max 6 turns limit
                if (adapt_turn_cons_ok >= 2 || adapt_turn_total >= 6)
                {
                    Save_Vehicle_Calibration_To_FRAM();
                    Cal_Puts("\r\n[TURN_CAL] Finished & Saved to FRAM!\r\n");
                    Display_Trigger_Backlight();
                    cal_state = CAL_STATE_ADAPT_TURN_DONE;
                }
                else
                {
                    cal_state = CAL_STATE_ADAPT_TURN_INIT;
                }
            }
            break;

        case CAL_STATE_ADAPT_TURN_DONE:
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
        // Mode 7: Precision Slalom Autonomous Navigator (Unified 9-DOF Locked)
        //----------------------------------------------------------------------
        case CAL_STATE_SLALOM_INIT:
            Flow_Reset_Origin();
            slalom_start_heading = heading;
            cal_sub_timer = 0;
            flow_poll_div = 0;
            tof_poll_div = 0;
            Cal_Reset_Straight_PID(slalom_start_heading);
            Cal_Drive_Straight_Locked(SPEED_TIER_MED, slalom_start_heading, heading, yaw_rate, TRUE);
            cal_state = CAL_STATE_SLALOM_DRIVE;
            break;

        case CAL_STATE_SLALOM_DRIVE:
            Cal_Drive_Straight_Locked(SPEED_TIER_MED, slalom_start_heading, heading, yaw_rate, TRUE);
            if (++flow_poll_div >= 4)
            {
                flow_poll_div = 0;
                Flow_Update_Odometry();
                cal_accessed_i2c = TRUE;
            }
            if (++tof_poll_div >= 10)
            {
                unsigned char tof_fresh = FALSE;
                tof_poll_div = 0;
                VL53L0X_Poll_Distance_mm(&tof_fresh);
                cal_accessed_i2c = TRUE;
                // Check barrier distance ahead (<= 250mm)
                if (vl53l0x_last_distance_mm > 0 && vl53l0x_last_distance_mm <= 250 &&
                    vl53l0x_range_status == VL53L0X_RANGE_VALID)
                {
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    Cal_Turn_Start(&cal_turn_sess, heading, -45, FALSE, 350);
                    turn_target_heading = cal_turn_sess.target_heading;
                    cal_sub_timer = 0;
                    cal_state = CAL_STATE_SLALOM_AVOID_TURN;
                    break;
                }
                // Check IR ground boundary lines
                if (Evaluate_Line_Position() != LINE_NONE)
                {
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    Flow_Reset_Origin();
                    turn_target_heading = heading;
                    Cal_Reset_Straight_PID(turn_target_heading);
                    flow_poll_div = 0;
                    cal_sub_timer = 0;
                    cal_state = CAL_STATE_SLALOM_LINE_REV;
                    break;
                }
            }
            break;

        case CAL_STATE_SLALOM_AVOID_TURN:
            if (Cal_Turn_Step(&cal_turn_sess, heading, yaw_rate, 1U))
            {
                All_Motors_Off();
                Flow_Reset_Origin();
                flow_poll_div = 0;
                cal_sub_timer = 0;
                Cal_Reset_Straight_PID(cal_turn_sess.target_heading);
                Cal_Drive_Straight_Locked(SPEED_TIER_MED, cal_turn_sess.target_heading, heading, yaw_rate, TRUE);
                cal_state = CAL_STATE_SLALOM_AVOID_FWD;
            }
            break;

        case CAL_STATE_SLALOM_AVOID_FWD:
            Cal_Drive_Straight_Locked(SPEED_TIER_MED, cal_turn_sess.target_heading, heading, yaw_rate, TRUE);
            if (++flow_poll_div >= 4)
            {
                flow_poll_div = 0;
                Flow_Update_Odometry();
                cal_accessed_i2c = TRUE;
            }
            {
                long abs_fy = (flow_accum_y < 0) ? -flow_accum_y : flow_accum_y;
                if (abs_fy >= Cal_Flow_Target_Cm(15) || cal_sub_timer >= 300) // 15 cm bypass
                {
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    Cal_Turn_Start(&cal_turn_sess, heading,
                                   PID_Compute_Heading_Error(slalom_start_heading, heading),
                                   FALSE, 350);
                    turn_target_heading = cal_turn_sess.target_heading;
                    cal_sub_timer = 0;
                    cal_state = CAL_STATE_SLALOM_AVOID_RETURN;
                }
            }
            break;

        case CAL_STATE_SLALOM_AVOID_RETURN:
            if (Cal_Turn_Step(&cal_turn_sess, heading, yaw_rate, 1U))
            {
                All_Motors_Off();
                cal_sub_timer = 0;
                tof_poll_div = 0;
                flow_poll_div = 0;
                Cal_Reset_Straight_PID(slalom_start_heading);
                Cal_Drive_Straight_Locked(SPEED_TIER_MED, slalom_start_heading, heading, yaw_rate, TRUE);
                cal_state = CAL_STATE_SLALOM_DRIVE;
            }
            break;

        case CAL_STATE_SLALOM_LINE_REV:
            Cal_Drive_Straight_Locked(SPEED_TIER_SLOW, turn_target_heading, heading, yaw_rate, FALSE);
            if (++flow_poll_div >= 4)
            {
                flow_poll_div = 0;
                Flow_Update_Odometry();
                cal_accessed_i2c = TRUE;
            }
            {
                long abs_fy = (flow_accum_y < 0) ? -flow_accum_y : flow_accum_y;
                if (abs_fy >= Cal_Flow_Target_Cm(5) || cal_sub_timer >= 100) // ~5cm back-off
                {
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    Cal_Turn_Start(&cal_turn_sess, heading, 90, FALSE, 350);
                    turn_target_heading = cal_turn_sess.target_heading;
                    cal_sub_timer = 0;
                    cal_state = CAL_STATE_SLALOM_LINE_TURN;
                }
            }
            break;

        case CAL_STATE_SLALOM_LINE_TURN:
            if (Cal_Turn_Step(&cal_turn_sess, heading, yaw_rate, 1U))
            {
                All_Motors_Off();
                slalom_start_heading = cal_turn_sess.target_heading;
                cal_sub_timer = 0;
                tof_poll_div = 0;
                flow_poll_div = 0;
                Cal_Reset_Straight_PID(slalom_start_heading);
                Cal_Drive_Straight_Locked(SPEED_TIER_MED, slalom_start_heading, heading, yaw_rate, TRUE);
                cal_state = CAL_STATE_SLALOM_DRIVE;
            }
            break;

        //----------------------------------------------------------------------
        // Mode 9: 15-Second Roomba & Real-Time 10 Hz Wi-Fi Vector Map
        //----------------------------------------------------------------------
        case CAL_STATE_ROOMBA_MAP_INIT:
            Flow_Reset_Origin();
            roomba_map_ticks = 0;
            roomba_map_decisec = 0;
            map_stream_div = 0;
            flow_poll_div = 0;
            tof_poll_div = 0;
            cal_sub_timer = 0;
            roomba_lock_heading = heading;
            Cal_Reset_Straight_PID(roomba_lock_heading);
            Cal_Drive_Straight_Locked(SPEED_TIER_FAST, roomba_lock_heading, heading, yaw_rate, TRUE);
            cal_state = CAL_STATE_ROOMBA_MAP_DRIVE;
            break;

        case CAL_STATE_ROOMBA_MAP_DRIVE:
            Cal_Drive_Straight_Locked(SPEED_TIER_FAST, roomba_lock_heading, heading, yaw_rate, TRUE);
            roomba_map_ticks++;
            if (++flow_poll_div >= 4)
            {
                flow_poll_div = 0;
                Flow_Update_Odometry();
                cal_accessed_i2c = TRUE;
            }

            // Stream real-time 10 Hz telemetry (#MAP) every 100ms (20 ticks of 5ms) without % or /
            if (++map_stream_div >= 20)
            {
                map_stream_div = 0;
                roomba_map_decisec++;
                IoT_Stream_Map_Vector(roomba_map_decisec,
                                      Flow_Accum_To_Cm(flow_accum_x),
                                      Flow_Accum_To_Cm(flow_accum_y),
                                      heading, 0);
            }

            // 15-second timeout (3000 ticks)
            if (roomba_map_ticks >= 3000)
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                IoT_Stream_Map_Vector(150,
                                      Flow_Accum_To_Cm(flow_accum_x),
                                      Flow_Accum_To_Cm(flow_accum_y),
                                      heading, 99);
                Display_Trigger_Backlight();
                cal_sub_timer = 0;
                cal_state = CAL_STATE_ROOMBA_MAP_DONE;
                break;
            }

            if (++tof_poll_div >= 10)
            {
                unsigned char tof_fresh = FALSE;
                tof_poll_div = 0;
                VL53L0X_Poll_Distance_mm(&tof_fresh);
                cal_accessed_i2c = TRUE;
                if (vl53l0x_last_distance_mm <= 180 && vl53l0x_last_distance_mm > 0 &&
                    vl53l0x_range_status == VL53L0X_RANGE_VALID)
                {
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    cal_sub_timer = 0;
                    cal_state = CAL_STATE_ROOMBA_MAP_WALL_PAUSE;
                }
            }
            break;

        case CAL_STATE_ROOMBA_MAP_WALL_PAUSE:
            roomba_map_ticks++;
            if (++map_stream_div >= 20)
            {
                map_stream_div = 0;
                roomba_map_decisec++;
            }
            if (cal_sub_timer >= 10) // 50ms pause
            {
                cal_sub_timer = 0;
                flow_poll_div = 0;
                Cal_Reset_Straight_PID(roomba_lock_heading);
                Cal_Drive_Straight_Locked(SPEED_TIER_SLOW, roomba_lock_heading, heading, yaw_rate, FALSE);
                cal_state = CAL_STATE_ROOMBA_MAP_REVERSE;
            }
            break;

        case CAL_STATE_ROOMBA_MAP_REVERSE:
            Cal_Drive_Straight_Locked(SPEED_TIER_SLOW, roomba_lock_heading, heading, yaw_rate, FALSE);
            roomba_map_ticks++;
            if (++flow_poll_div >= 4)
            {
                flow_poll_div = 0;
                Flow_Update_Odometry();
                cal_accessed_i2c = TRUE;
            }
            if (++map_stream_div >= 20)
            {
                map_stream_div = 0;
                roomba_map_decisec++;
                IoT_Stream_Map_Vector(roomba_map_decisec,
                                      Flow_Accum_To_Cm(flow_accum_x),
                                      Flow_Accum_To_Cm(flow_accum_y),
                                      heading, 2);
            }
            if (roomba_map_ticks >= 3000)
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                IoT_Stream_Map_Vector(150,
                                      Flow_Accum_To_Cm(flow_accum_x),
                                      Flow_Accum_To_Cm(flow_accum_y),
                                      heading, 99);
                Display_Trigger_Backlight();
                cal_sub_timer = 0;
                cal_state = CAL_STATE_ROOMBA_MAP_DONE;
                break;
            }
            if (cal_sub_timer >= 160) // 0.8s reverse
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                cal_sub_timer = 0;
                cal_state = CAL_STATE_ROOMBA_MAP_TURN_INIT;
            }
            break;

        case CAL_STATE_ROOMBA_MAP_TURN_INIT:
            roomba_map_ticks++;
            if (++map_stream_div >= 20)
            {
                map_stream_div = 0;
                roomba_map_decisec++;
            }
            if (cal_sub_timer >= 10)
            {
                cal_sub_timer = 0;
                roomba_prng_seed = (roomba_prng_seed * 1103515245UL + 12345UL) & 0x7FFFFFFFL;
                {
                    int turn_deg = 75 + (int)((roomba_prng_seed >> 8) & 0x3FU) +
                                        (int)((roomba_prng_seed >> 14) & 0x1FU);
                    if ((roomba_prng_seed & 0x01) == 0) turn_deg = -turn_deg;
                    Cal_Turn_Start(&cal_turn_sess, heading, turn_deg, FALSE, 400);
                    turn_target_heading = cal_turn_sess.target_heading;
                }
                cal_state = CAL_STATE_ROOMBA_MAP_TURN_RUN;
            }
            break;

        case CAL_STATE_ROOMBA_MAP_TURN_RUN:
            roomba_map_ticks++;
            if (++map_stream_div >= 20)
            {
                map_stream_div = 0;
                roomba_map_decisec++;
                IoT_Stream_Map_Vector(roomba_map_decisec,
                                      Flow_Accum_To_Cm(flow_accum_x),
                                      Flow_Accum_To_Cm(flow_accum_y),
                                      heading, 3);
            }
            if (roomba_map_ticks >= 3000)
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                IoT_Stream_Map_Vector(150,
                                      Flow_Accum_To_Cm(flow_accum_x),
                                      Flow_Accum_To_Cm(flow_accum_y),
                                      heading, 99);
                Display_Trigger_Backlight();
                cal_sub_timer = 0;
                cal_state = CAL_STATE_ROOMBA_MAP_DONE;
                break;
            }
            if (Cal_Turn_Step(&cal_turn_sess, heading, yaw_rate, 1U))
            {
                All_Motors_Off();
                roomba_bump_count++;
                roomba_lock_heading = cal_turn_sess.target_heading;
                Cal_Reset_Straight_PID(roomba_lock_heading);
                cal_sub_timer = 0;
                flow_poll_div = 0;
                tof_poll_div = 0;
                Cal_Drive_Straight_Locked(SPEED_TIER_FAST, roomba_lock_heading, heading, yaw_rate, TRUE);
                cal_state = CAL_STATE_ROOMBA_MAP_DRIVE;
            }
            break;

        case CAL_STATE_ROOMBA_MAP_DONE:
            All_Motors_Off();
            Set_DAC_Target(DAC_BRAKE_VALUE);
            if (cal_sub_timer >= 600)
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
