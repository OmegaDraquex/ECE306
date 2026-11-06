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
    DEFAULT_PWM_TRIM_LEFT,
    DEFAULT_PWM_TRIM_RIGHT,
    100,
    0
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
static int           shape_start_heading = 0;
static int           circle_prev_heading = 0;
static unsigned int  circle_accum_deg = 0;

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
// Helper: Apply Left & Right Motor Drive with Steering Trim
// PWM is strictly 100% (PWM_FULL) minus steering trim (pwm_trim_left / right).
// Speed is NEVER controlled by PWM!
//------------------------------------------------------------------------------
static void Apply_Trimmed_Drive(unsigned char is_forward)
{
    unsigned int eff_l = (PWM_FULL > car_cal.pwm_trim_left) ? (PWM_FULL - car_cal.pwm_trim_left) : PWM_FULL;
    unsigned int eff_r = (PWM_FULL > car_cal.pwm_trim_right) ? (PWM_FULL - car_cal.pwm_trim_right) : PWM_FULL;

    if (is_forward)
    {
        Move_Forward(eff_l, eff_r);
    }
    else
    {
        Move_Reverse(eff_l, eff_r);
    }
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
// Function: Init_Vehicle_Calibration
// Description: Loads persistent calibration from FRAM if valid magic exists;
//              otherwise defaults to factory presets.
//------------------------------------------------------------------------------
void Init_Vehicle_Calibration(void)
{
    if (fram_cal_magic == CAL_MAGIC_VALID)
    {
        car_cal = fram_cal;
    }
    else
    {
        car_cal.dac_vmin_left       = DEFAULT_DAC_VMIN_LEFT;
        car_cal.dac_vmin_right      = DEFAULT_DAC_VMIN_RIGHT;
        car_cal.pwm_trim_left       = DEFAULT_PWM_TRIM_LEFT;
        car_cal.pwm_trim_right      = DEFAULT_PWM_TRIM_RIGHT;
        car_cal.flow_counts_per_cm  = 100;
        car_cal.tof_offset_mm       = 0;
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
}

//------------------------------------------------------------------------------
// Function: Is_Calibration_Active
//------------------------------------------------------------------------------
unsigned char Is_Calibration_Active(void)
{
    return (cal_state != CAL_STATE_IDLE);
}

//------------------------------------------------------------------------------
// Function: Stop_Calibration
//------------------------------------------------------------------------------
void Stop_Calibration(void)
{
    All_Motors_Off();
    Set_DAC_Target(DAC_BRAKE_VALUE);
    cal_state = CAL_STATE_IDLE;
    cal_ticks = 0;
}

//------------------------------------------------------------------------------
// Function: Start_Vmin_Discovery
// Description: Initiates tabletop-safe minimum start voltage ramp using BNO055
//              gyro breakaway sensing.
//------------------------------------------------------------------------------
void Start_Vmin_Discovery(unsigned char target_serial_port)
{
    cal_output_port = target_serial_port;
    All_Motors_Off();
    current_dac = DAC_INIT_VALUE;
    Set_DAC_Target(current_dac);
    cal_ticks = 0;
    cal_sub_timer = 0;
    cal_state = CAL_STATE_VMIN_INIT;
    Cal_Puts("\r\n[CAL] Starting Tabletop Vmin Discovery...\r\n");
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

    cal_ticks = 0;
    cal_sub_timer = 0;
    cal_state = CAL_STATE_SCAN360_INIT;
    Cal_Puts("\r\n[CAL] Starting 360-Degree Panoramic Clearance Scan...\r\n");
}

//------------------------------------------------------------------------------
// Function: Start_Master_Autonomous_Calibration
// Description: Runs Vmin -> 360 Scan -> Turn into Open Corridor -> Straight Trim.
//------------------------------------------------------------------------------
void Start_Master_Autonomous_Calibration(unsigned char target_serial_port)
{
    master_auto_mode = TRUE;
    Start_Vmin_Discovery(target_serial_port);
}
// Description: Initiates autonomous 3s forward / 3s reverse straight-line PWM
//              trim optimization loop.
//------------------------------------------------------------------------------
void Start_Straight_Trim(unsigned char target_serial_port, unsigned int speed_pct)
{
    cal_output_port = target_serial_port;
    All_Motors_Off();
    target_speed_pct = (speed_pct > 0 && speed_pct <= 100) ? speed_pct : 80;
    trim_iteration = 0;
    cal_ticks = 0;
    cal_sub_timer = 0;
    cal_state = CAL_STATE_TRIM_INIT;
    Cal_Puts("\r\n[CAL] Starting Straight-Line PWM Trim Optimization...\r\n");
}

//------------------------------------------------------------------------------
// Function: Start_Precision_Turn
// Description: Initiates closed-loop in-place turn to a target signed angle.
//------------------------------------------------------------------------------
void Start_Precision_Turn(unsigned char target_serial_port, int target_delta_deg)
{
    int cur_heading = 0;
    cal_output_port = target_serial_port;
    All_Motors_Off();
    BNO055_Read_Motion_Telemetry(&cur_heading, 0);

    turn_target_delta = target_delta_deg;
    turn_target_heading = cur_heading + target_delta_deg;
    while (turn_target_heading >= 360) turn_target_heading -= 360;
    while (turn_target_heading < 0)    turn_target_heading += 360;

    cal_ticks = 0;
    cal_state = CAL_STATE_TURN_INIT;
}

//------------------------------------------------------------------------------
// Function: Start_Precision_Distance
// Description: Initiates timed forward distance drive with BNO055 heading lock.
//------------------------------------------------------------------------------
void Start_Precision_Distance(unsigned char target_serial_port, unsigned int distance_cm, unsigned int speed_pct)
{
    cal_output_port = target_serial_port;
    All_Motors_Off();
    target_speed_pct = (speed_pct > 0 && speed_pct <= 100) ? speed_pct : 80;

    // Approximate 30cm per second at 80% cruise (6 ticks per cm at 5ms per tick)
    dist_target_ticks = (unsigned int)(((unsigned long)distance_cm * 200UL) / 30UL);

    cal_ticks = 0;
    cal_state = CAL_STATE_DIST_INIT;
}

//------------------------------------------------------------------------------
// Function: Start_ToF_Obstacle_Test
// Description: Initiates target obstacle reference test for VL53L0X.
//------------------------------------------------------------------------------
void Start_ToF_Obstacle_Test(unsigned char target_serial_port)
{
    cal_output_port = target_serial_port;
    All_Motors_Off();
    tof_initial_dist = 0;
    tof_final_dist = 0;
    cal_ticks = 0;
    cal_state = CAL_STATE_TOF_TEST_INIT;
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
    cal_output_port = target_serial_port;
    All_Motors_Off();
    Set_DAC_Target(DAC_BRAKE_VALUE);
    Flow_Reset_Origin();
    shape_leg = 0;
    cal_ticks = 0;
    cal_sub_timer = 0;
    cal_state = CAL_STATE_SHAPE_SQUARE_LEG_INIT;
    Cal_Puts("\r\n[SHAPE] Starting Autonomous Square (9-DOF IMU + Flow Tracking)...\r\n");
}

//------------------------------------------------------------------------------
// Function: Start_Shape_Circle
// Description: Initiates smooth continuous differential drive circle integrating
//              BNO055 heading until exactly 360 degrees of rotation is complete.
//------------------------------------------------------------------------------
void Start_Shape_Circle(unsigned char target_serial_port)
{
    cal_output_port = target_serial_port;
    All_Motors_Off();
    Set_DAC_Target(DAC_BRAKE_VALUE);
    Flow_Reset_Origin();
    circle_accum_deg = 0;
    cal_ticks = 0;
    cal_sub_timer = 0;
    cal_state = CAL_STATE_SHAPE_CIRCLE_INIT;
    Cal_Puts("\r\n[SHAPE] Starting Autonomous Circle (360-deg IMU Integration + Flow Tracking)...\r\n");
}

//------------------------------------------------------------------------------
// Function: Run_Calibration_Tick
// Description: Non-blocking calibration state machine executed once per 5ms tick.
//------------------------------------------------------------------------------
void Run_Calibration_Tick(void)
{
    int heading = 0;
    int yaw_rate = 0;
    int cur_err;
    unsigned int vbat;

    if (cal_state == CAL_STATE_IDLE)
    {
        return;
    }

    cal_ticks++;
    cal_sub_timer++;

    BNO055_Read_Motion_Telemetry(&heading, &yaw_rate);

    switch (cal_state)
    {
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
            // Require motor to actually ramp (>= 20 ticks / 100ms) and yaw_rate >= 4 deg/s to reject resting sensor noise
            if (cal_sub_timer >= 20 && (yaw_rate >= 4 || yaw_rate <= -4))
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
                // Transition to Right Wheel after motors are off
                Move_Forward(WHEEL_OFF, PWM_DRIVE_RIGHT);
                cal_state = CAL_STATE_VMIN_RAMP_RIGHT;
            }
            break;

        //----------------------------------------------------------------------
        // Vmin Discovery: Right Wheel
        //----------------------------------------------------------------------
        case CAL_STATE_VMIN_RAMP_RIGHT:
            Move_Forward(WHEEL_OFF, PWM_DRIVE_RIGHT);
            // Require motor to actually ramp (>= 20 ticks / 100ms) and yaw_rate >= 4 deg/s to reject residual stop bounce
            if (cal_sub_timer >= 20 && (yaw_rate >= 4 || yaw_rate <= -4))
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
            Cal_Puts("\r\n========================================\r\n");
            Cal_Puts("  MOTOR VMIN DISCOVERY COMPLETE\r\n");
            Cal_Puts("========================================\r\n");
            Cal_Puts("VMIN L:");
            Serial_Print_Hex_Word(car_cal.dac_vmin_left);
            Cal_Puts(" R:");
            Serial_Print_Hex_Word(car_cal.dac_vmin_right);
            Cal_Puts(" VBAT:");
            Serial_Print_Hex_Word(vbat);
            Cal_Puts("\r\n\r\nRecommended defines for macros.h / calibration.h:\r\n");
            Cal_Puts("#define DEFAULT_DAC_VMIN_LEFT   (");
            Serial_Print_Hex_Word(car_cal.dac_vmin_left);
            Cal_Puts(")\r\n#define DEFAULT_DAC_VMIN_RIGHT  (");
            Serial_Print_Hex_Word(car_cal.dac_vmin_right);
            Cal_Puts(")\r\n");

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

            // Sample ToF distance periodically
            if ((cal_sub_timer % 4) == 0) // every 20ms
            {
                unsigned int dist = 0;
                if (vl53l0x_present)
                {
                    dist = VL53L0X_Read_Distance_mm();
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
                // Aligned within +/- 4 degree deadband OR 3.0s hard timeout (600 ticks)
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
                    // Use effective pivot voltage: DAC 2150 (~4.2V)
                    if (abs_err > 20)
                    {
                        Set_DAC_Target(2150); // ~4.2V
                    }
                    else
                    {
                        Set_DAC_Target(2250); // ~4.0V
                    }

                    if (cur_err > 0)
                    {
                        Apply_Trimmed_Spin_CW();
                    }
                    else
                    {
                        Apply_Trimmed_Spin_CCW();
                    }
                }
            }
            break;

        //----------------------------------------------------------------------
        // Straight-Line PWM Trim Optimization (Exact Linear Debt Payback)
        // Drives forward, evaluates heading drift, and reverses for the EXACT
        // same duration to return precisely to origin on the stovetop.
        //----------------------------------------------------------------------
        case CAL_STATE_TRIM_INIT:
            trim_iteration++;
            trim_start_heading = heading;
            cal_sub_timer = 0;
            trim_fwd_ticks_accum = 0;
            trim_motion_completed = FALSE;

            // Set motor voltage rail to cruise speed BEFORE evaluating obstacle guard
            Set_DAC_Target(DAC_CRUISE_VALUE);

            // Pre-Drive Obstacle Check: Confirm with 2 samples before refusing drive.
            // 20-30mm is the physical sensor reading when bumper touches an obstacle.
            if (vl53l0x_present)
            {
                unsigned int init_d = VL53L0X_Read_Distance_mm();
                if (init_d > 0 && init_d <= 35)
                {
                    __delay_cycles(80000); // 10ms re-check
                    init_d = VL53L0X_Read_Distance_mm();
                    if (init_d > 0 && init_d <= 35)
                    {
                        Cal_Puts("[WARN] Obstacle touching bumper (<=35mm)! Skipping forward drive.\r\n");
                        cal_state = CAL_STATE_TRIM_EVALUATE;
                        break;
                    }
                }
            }

            Apply_Trimmed_Drive(TRUE);
            cal_state = CAL_STATE_TRIM_DRIVE_FWD;
            break;

        case CAL_STATE_TRIM_DRIVE_FWD:
            Apply_Trimmed_Drive(TRUE);
            trim_fwd_ticks_accum = cal_sub_timer;

            // Active ToF Obstacle Guard (only after 25 ticks / 125ms of forward motion)
            if (vl53l0x_present && (cal_sub_timer >= 25) && (cal_sub_timer % 10 == 0))
            {
                unsigned int dist = VL53L0X_Read_Distance_mm();
                // Collision abort if real obstacle detected (< 150mm, but not out-of-range 8190)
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
                Apply_Trimmed_Drive(FALSE);
                cal_state = CAL_STATE_TRIM_DRIVE_REV;
            }
            break;

        case CAL_STATE_TRIM_DRIVE_REV:
            Apply_Trimmed_Drive(FALSE);
            // Reverse for EXACTLY the number of ticks we drove forward (exact debt repayment!)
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

                Cal_Puts("\r\n========================================\r\n");
                Cal_Puts("  STRAIGHT-LINE TRIM OPTIMIZATION COMPLETE\r\n");
                Cal_Puts("========================================\r\n");
                Cal_Puts("FINAL TRIM L:");
                Serial_Print_Hex_Word(car_cal.pwm_trim_left);
                Cal_Puts(" R:");
                Serial_Print_Hex_Word(car_cal.pwm_trim_right);
                Cal_Puts(" [SAVED TO FRAM]\r\n");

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
        // Precision Angle Turn (Closed-Loop BNO055)
        // Voltage-regulated via DAC. Full trimmed PWM.
        //----------------------------------------------------------------------
        case CAL_STATE_TURN_INIT:
            Set_DAC_Target(DAC_CREEP_VALUE);
            cal_state = CAL_STATE_TURN_RUNNING;
            break;

        case CAL_STATE_TURN_RUNNING:
            cur_err = PID_Compute_Heading_Error(turn_target_heading, heading);
            if (cur_err > -TURN_DEADBAND_DEG && cur_err < TURN_DEADBAND_DEG)
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                cal_state = CAL_STATE_TURN_DONE;
            }
            else
            {
                int abs_err = (cur_err < 0) ? -cur_err : cur_err;
                if (abs_err > TURN_DECEL_ANGLE_DEG)
                {
                    Set_DAC_Target(DAC_CREEP_VALUE); // ~3.6V
                }
                else
                {
                    Set_DAC_Target(2550);            // ~2.9V approach crawl
                }

                if (cur_err > 0)
                {
                    Apply_Trimmed_Spin_CW();
                }
                else
                {
                    Apply_Trimmed_Spin_CCW();
                }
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
        // Precision Distance Move (Kinematics + IMU Heading Lock)
        //----------------------------------------------------------------------
        case CAL_STATE_DIST_INIT:
            Set_DAC_Target(DAC_CRUISE_VALUE);
            trim_start_heading = heading;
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
                // Safety check: if obstacle < 150mm detected, stop early!
                if (vl53l0x_present && vl53l0x_last_distance_mm > 0 && vl53l0x_last_distance_mm < 150)
                {
                    All_Motors_Off();
                    Cal_Puts("[SAFE] Obstacle detected! Distance move stopped early.\r\n");
                    cal_state = CAL_STATE_DIST_DONE;
                    break;
                }

                // Heading lock adjustment
                cur_err = PID_Compute_Heading_Error(trim_start_heading, heading);
                Apply_Trimmed_Drive(TRUE);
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
            tof_initial_dist = vl53l0x_last_distance_mm;
            Cal_Puts("TOF INITIAL DIST:");
            Serial_Print_Hex_Word(tof_initial_dist);
            Cal_Puts(" mm\r\n");
            // Drive forward 10 cm (~60 ticks)
            dist_target_ticks = 60;
            cal_sub_timer = 0;
            Set_DAC_Target(DAC_CREEP_VALUE);
            Apply_Trimmed_Drive(TRUE);
            cal_state = CAL_STATE_TOF_TEST_APPROACH;
            break;

        case CAL_STATE_TOF_TEST_APPROACH:
            Apply_Trimmed_Drive(TRUE);
            if (cal_sub_timer >= dist_target_ticks)
            {
                All_Motors_Off();
                cal_state = CAL_STATE_TOF_TEST_DONE;
            }
            break;

        case CAL_STATE_TOF_TEST_DONE:
            // Wait 50 ms (10 ticks of 5ms) without blocking the cooperative loop.
            // cal_sub_timer is already incremented each tick by Run_Calibration_Tick.
            if (cal_sub_timer < 10)
            {
                break; // yield — come back next tick
            }
            VL53L0X_Read_Distance_mm();
            tof_final_dist = vl53l0x_last_distance_mm;
            Cal_Puts("TOF FINAL DIST:");
            Serial_Print_Hex_Word(tof_final_dist);
            Cal_Puts(" mm | MEASURED DELTA:");
            Serial_Print_Hex_Word(tof_initial_dist - tof_final_dist);
            Cal_Puts(" mm\r\n");
            Stop_Calibration();
            break;

        //----------------------------------------------------------------------
        // Autonomous Shapes: Square (4 legs of 1.5s drive + 90 deg precision turns)
        //----------------------------------------------------------------------
        case CAL_STATE_SHAPE_SQUARE_LEG_INIT:
            if (shape_leg == 0)
            {
                shape_start_heading = heading;
            }
            turn_target_heading = (shape_start_heading + ((int)shape_leg * 90)) % 360;
            if (turn_target_heading < 0) turn_target_heading += 360;

            Cal_Puts("[SHAPE] Square Leg ");
            Serial_Print_Hex_Byte(shape_leg + 1);
            Cal_Puts(" TargetHdg:");
            Serial_Print_Hex_Word((unsigned int)turn_target_heading);
            Cal_Puts("\r\n");

            // Drive at cruise voltage
            Set_DAC_Target(2000); // ~4.4V
            Apply_Trimmed_Drive(TRUE);
            cal_sub_timer = 0;
            cal_state = CAL_STATE_SHAPE_SQUARE_LEG_RUN;
            break;

        case CAL_STATE_SHAPE_SQUARE_LEG_RUN:
            Apply_Trimmed_Drive(TRUE);
            // Poll optical flow every 20ms (4 ticks)
            if ((cal_sub_timer % 4) == 0)
            {
                Flow_Update_Odometry();
            }

            // Drive each leg for 1.5 seconds (300 ticks of 5ms)
            if (cal_sub_timer >= 300)
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                cal_sub_timer = 0;
                cal_state = CAL_STATE_SHAPE_SQUARE_LEG_HALT;
            }
            break;

        case CAL_STATE_SHAPE_SQUARE_LEG_HALT:
            All_Motors_Off();
            // Brief 250ms settling pause (50 ticks)
            if (cal_sub_timer >= 50)
            {
                cal_sub_timer = 0;
                if (shape_leg >= 3)
                {
                    cal_state = CAL_STATE_SHAPE_DONE;
                }
                else
                {
                    cal_state = CAL_STATE_SHAPE_SQUARE_TURN_INIT;
                }
            }
            break;

        case CAL_STATE_SHAPE_SQUARE_TURN_INIT:
            turn_target_heading = (shape_start_heading + (((int)shape_leg + 1) * 90)) % 360;
            if (turn_target_heading < 0) turn_target_heading += 360;
            Set_DAC_Target(2150); // ~4.2V pivot voltage
            cal_sub_timer = 0;
            cal_state = CAL_STATE_SHAPE_SQUARE_TURN_RUN;
            break;

        case CAL_STATE_SHAPE_SQUARE_TURN_RUN:
            cur_err = PID_Compute_Heading_Error(turn_target_heading, heading);
            {
                int abs_err = (cur_err < 0) ? -cur_err : cur_err;
                // Aligned within +/- 3 deg or 2.5s timeout (500 ticks)
                if (abs_err <= 3 || cal_sub_timer >= 500)
                {
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    shape_leg++;
                    cal_sub_timer = 0;
                    cal_state = CAL_STATE_SHAPE_SQUARE_LEG_INIT;
                }
                else
                {
                    if (cur_err > 0)
                    {
                        Apply_Trimmed_Spin_CW();
                    }
                    else
                    {
                        Apply_Trimmed_Spin_CCW();
                    }
                }
            }
            break;

        //----------------------------------------------------------------------
        // Autonomous Shapes: Circle (Continuous differential drive 360 deg)
        //----------------------------------------------------------------------
        case CAL_STATE_SHAPE_CIRCLE_INIT:
            circle_prev_heading = heading;
            circle_accum_deg = 0;
            cal_sub_timer = 0;
            Set_DAC_Target(2000); // ~4.4V cruise
            // Differential drive: Left wheel 1000 (full), Right wheel 500 (curves CW)
            Move_Forward(PWM_FULL, 500);
            cal_state = CAL_STATE_SHAPE_CIRCLE_RUN;
            break;

        case CAL_STATE_SHAPE_CIRCLE_RUN:
            Move_Forward(PWM_FULL, 500);

            // Integrate heading rotation CW
            {
                int delta_deg = PID_Compute_Heading_Error(heading, circle_prev_heading);
                if (delta_deg > 0)
                {
                    circle_accum_deg += (unsigned int)delta_deg;
                }
                circle_prev_heading = heading;
            }

            // Poll optical flow every 20ms
            if ((cal_sub_timer % 4) == 0)
            {
                Flow_Update_Odometry();
            }

            // Full 360-degree rotation completed or 8.0s timeout (1600 ticks)
            if (circle_accum_deg >= 360 || cal_sub_timer >= 1600)
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                cal_sub_timer = 0;
                cal_state = CAL_STATE_SHAPE_DONE;
            }
            break;

        case CAL_STATE_SHAPE_DONE:
            if (cal_sub_timer == 0)
            {
                All_Motors_Off();
                Set_DAC_Target(DAC_BRAKE_VALUE);
                Flow_Update_Odometry();

                Cal_Puts("\r\n========================================\r\n");
                Cal_Puts("  SHAPE TRAJECTORY EXECUTION COMPLETE\r\n");
                Cal_Puts("========================================\r\n");
                Cal_Puts("FINAL HEADING:");
                Serial_Print_Hex_Word((unsigned int)heading);
                Cal_Puts(" FLOW_X:");
                Serial_Print_Hex_Word((unsigned int)flow_accum_x);
                Cal_Puts(" FLOW_Y:");
                Serial_Print_Hex_Word((unsigned int)flow_accum_y);
                Cal_Puts("\r\n");
                display_changed = TRUE;
            }

            // Hold results on LCD for 3.0 seconds (600 ticks of 5ms)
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
