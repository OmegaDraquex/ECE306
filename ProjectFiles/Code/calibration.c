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
static unsigned char master_auto_mode = FALSE;

extern volatile unsigned int time_ticks_5ms;
extern volatile unsigned char display_changed;
extern char display_line[DISPLAY_LINES][MAX_CHARS];

//------------------------------------------------------------------------------
// Helper: Print formatted string over designated telemetry port (USB or Wi-Fi)
//------------------------------------------------------------------------------
static void Cal_Puts(const char *str)
{
    Serial_Puts(cal_output_port, str);
}
// Helper functions for printing hex values
static void Serial_Print_Hex_Byte_Port(unsigned char port, unsigned char val)
{
    static const char hex_chars[] = "0123456789ABCDEF";
    char buf[3];
    buf[0] = hex_chars[(val >> 4) & 0x0F];
    buf[1] = hex_chars[val & 0x0F];
    buf[2] = '\0';
    Serial_Puts(port, buf);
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
    Start_Scan360_Clear_Path(target_serial_port);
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
            if (yaw_rate >= VMIN_BREAKAWAY_DPS_THRESH || yaw_rate <= -VMIN_BREAKAWAY_DPS_THRESH)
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
                // Transition to Right Wheel
                Move_Forward(WHEEL_OFF, PWM_DRIVE_RIGHT);
                cal_state = CAL_STATE_VMIN_RAMP_RIGHT;
            }
            break;

        //----------------------------------------------------------------------
        // Vmin Discovery: Right Wheel
        //----------------------------------------------------------------------
        case CAL_STATE_VMIN_RAMP_RIGHT:
            Move_Forward(WHEEL_OFF, PWM_DRIVE_RIGHT);
            if (yaw_rate >= VMIN_BREAKAWAY_DPS_THRESH || yaw_rate <= -VMIN_BREAKAWAY_DPS_THRESH)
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
        // Phase 2: 360-Degree Panoramic Clearance Scan (Smooth slow pivot)
        // Regulated entirely by DAC motor rail voltage (car_cal.dac_vmin_left / right)
        // PWM is full 100% trimmed drive.
        //----------------------------------------------------------------------
        case CAL_STATE_SCAN360_INIT:
            {
                // Use discovered Vmin (or safe slow creep 2500)
                unsigned int slow_dac = (car_cal.dac_vmin_left > car_cal.dac_vmin_right) ?
                                        car_cal.dac_vmin_left : car_cal.dac_vmin_right;
                if (slow_dac < 2200) slow_dac = 2450; // clamp to gentle speed
                Set_DAC_Target(slow_dac);
            }
            cal_sub_timer = 0;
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
                    // Reject invalid sensor readings and out-of-range reflections
                    if (dist >= 120 && dist <= 2500)
                    {
                        if (dist > scan360_max_dist_mm)
                        {
                            scan360_max_dist_mm = dist;
                            scan360_best_heading = heading;
                        }
                    }
                }
            }

            // At slow Vmin speed, allow a full complete 360-degree sweep (~3.5 to 4.0s = 700-800 ticks)
            if (cal_sub_timer >= 750)
            {
                All_Motors_Off();
                Cal_Puts("[SCAN] Clear Path Found: Hdg=");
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
            // Regulate alignment speed via DAC
            cur_err = PID_Compute_Heading_Error(turn_target_heading, heading);
            {
                int abs_err = (cur_err < 0) ? -cur_err : cur_err;
                if (abs_err <= 3) // +/- 3 degree deadband for stable settling
                {
                    All_Motors_Off();
                    Set_DAC_Target(DAC_BRAKE_VALUE);
                    cal_sub_timer++;
                    // Settle within deadband for 150ms (30 ticks)
                    if (cal_sub_timer >= 30)
                    {
                        Cal_Puts("[SCAN] Aligned to Clearest Path! Starting Straight Trim...\r\n");
                        cal_sub_timer = 0;
                        trim_iteration = 0;
                        cal_state = CAL_STATE_TRIM_INIT;
                    }
                }
                else
                {
                    cal_sub_timer = 0;
                    // When close to target angle, drop DAC rail voltage to creep speed
                    if (abs_err > 25)
                    {
                        Set_DAC_Target(DAC_CREEP_VALUE); // ~3.6V
                    }
                    else
                    {
                        Set_DAC_Target(2550);            // ~2.9V slow crawl approach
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
        // Straight-Line PWM Trim Optimization (3s Fwd / 3s Rev)
        //----------------------------------------------------------------------
        case CAL_STATE_TRIM_INIT:
            trim_iteration++;
            trim_start_heading = heading;
            cal_sub_timer = 0;

            // Pre-Drive Obstacle Check: Refuse forward motion only if bumper is right at wall (< 80mm)
            if (vl53l0x_present)
            {
                unsigned int init_d = VL53L0X_Read_Distance_mm();
                if (init_d > 0 && init_d < 80)
                {
                    Cal_Puts("[WARN] Obstacle < 80mm directly ahead! Aborting forward drive.\r\n");
                    cal_state = CAL_STATE_TRIM_PAUSE_REV;
                    break;
                }
            }

            Set_DAC_Target(DAC_CRUISE_VALUE);
            Apply_Trimmed_Drive(TRUE);
            cal_state = CAL_STATE_TRIM_DRIVE_FWD;
            break;

        case CAL_STATE_TRIM_DRIVE_FWD:
            Apply_Trimmed_Drive(TRUE);

            // Active ToF Obstacle Guard (safety stop only if imminent bumper collision < 70mm)
            if (vl53l0x_present && (cal_sub_timer % 10 == 0))
            {
                unsigned int dist = VL53L0X_Read_Distance_mm();
                if (dist > 0 && dist < 70)
                {
                    All_Motors_Off();
                    Cal_Puts("[WARN] Obstacle within 70mm! Halting forward drive early.\r\n");
                    trim_heading_error = PID_Compute_Heading_Error(heading, trim_start_heading);
                    cal_sub_timer = 0;
                    cal_state = CAL_STATE_TRIM_PAUSE_REV;
                    break;
                }
            }

            if (cal_sub_timer >= TRIM_FORWARD_TICKS)
            {
                All_Motors_Off();
                trim_heading_error = PID_Compute_Heading_Error(heading, trim_start_heading);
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
            if (cal_sub_timer >= TRIM_REVERSE_TICKS)
            {
                All_Motors_Off();
                cal_state = CAL_STATE_TRIM_EVALUATE;
            }
            break;

        case CAL_STATE_TRIM_EVALUATE:
            Cal_Puts("[TRIM] Iter ");
            Serial_Print_Hex_Byte(trim_iteration);
            Cal_Puts(" Error:");
            Serial_Print_Hex_Word((unsigned int)trim_heading_error);
            Cal_Puts(" L:");
            Serial_Print_Hex_Word(car_cal.pwm_trim_left);
            Cal_Puts(" R:");
            Serial_Print_Hex_Word(car_cal.pwm_trim_right);
            Cal_Puts("\r\n");

            // Check if error is within tolerance (+/- 1 degree) or max iterations reached
            if ((trim_heading_error >= -TRIM_CONVERGED_DEG_TOL &&
                 trim_heading_error <= TRIM_CONVERGED_DEG_TOL) ||
                (trim_iteration >= TRIM_MAX_ITERATIONS))
            {
                cal_state = CAL_STATE_TRIM_DONE;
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

                cal_state = CAL_STATE_TRIM_INIT;
            }
            break;

        case CAL_STATE_TRIM_DONE:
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
            // Settle on completion screen so operator can inspect values
            cal_sub_timer = 0;
            display_changed = TRUE;
            cal_state = CAL_STATE_IDLE;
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

        default:
            cal_state = CAL_STATE_IDLE;
            break;
    }
}
