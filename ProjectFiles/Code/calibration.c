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

// Global calibration profiles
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
// Helper: Apply Left & Right PWM with Trim factors
//------------------------------------------------------------------------------
static void Apply_Trimmed_PWM(unsigned int base_pwm_l, unsigned int base_pwm_r, unsigned char is_forward)
{
    unsigned long eff_l = ((unsigned long)base_pwm_l * car_cal.pwm_trim_left) / 1000UL;
    unsigned long eff_r = ((unsigned long)base_pwm_r * car_cal.pwm_trim_right) / 1000UL;

    if (eff_l > CAL_PWM_PERIOD) eff_l = CAL_PWM_PERIOD;
    if (eff_r > CAL_PWM_PERIOD) eff_r = CAL_PWM_PERIOD;

    if (is_forward)
    {
        Move_Forward((unsigned int)eff_l, (unsigned int)eff_r);
    }
    else
    {
        Move_Reverse((unsigned int)eff_l, (unsigned int)eff_r);
    }
}

//------------------------------------------------------------------------------
// Function: Init_Calibration
// Description: Sets up default calibration values.
//------------------------------------------------------------------------------
void Init_Vehicle_Calibration(void)
{
    car_cal.dac_vmin_left       = DEFAULT_DAC_VMIN_LEFT;
    car_cal.dac_vmin_right      = DEFAULT_DAC_VMIN_RIGHT;
    car_cal.pwm_trim_left       = DEFAULT_PWM_TRIM_LEFT;
    car_cal.pwm_trim_right      = DEFAULT_PWM_TRIM_RIGHT;
    car_cal.flow_counts_per_cm  = 100;
    car_cal.tof_offset_mm       = 0;
    cal_state                   = CAL_STATE_IDLE;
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
// Function: Start_Straight_Trim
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
        //----------------------------------------------------------------------
        case CAL_STATE_VMIN_INIT:
            Set_DAC_Target(DAC_INIT_VALUE);
            current_dac = DAC_INIT_VALUE;
            cal_sub_timer = 0;
            // Ramp Left Wheel forward, Right Wheel stationary
            Move_Forward(CAL_PWM_BASE_80, 0);
            cal_state = CAL_STATE_VMIN_RAMP_LEFT;
            break;

        case CAL_STATE_VMIN_RAMP_LEFT:
            Move_Forward(CAL_PWM_BASE_80, 0);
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
                Move_Forward(0, CAL_PWM_BASE_80);
                cal_state = CAL_STATE_VMIN_RAMP_RIGHT;
            }
            break;

        //----------------------------------------------------------------------
        // Vmin Discovery: Right Wheel
        //----------------------------------------------------------------------
        case CAL_STATE_VMIN_RAMP_RIGHT:
            Move_Forward(0, CAL_PWM_BASE_80);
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
            Stop_Calibration();
            break;

        //----------------------------------------------------------------------
        // Straight-Line PWM Trim Optimization (3s Fwd / 3s Rev)
        //----------------------------------------------------------------------
        case CAL_STATE_TRIM_INIT:
            trim_iteration++;
            trim_start_heading = heading;
            cal_sub_timer = 0;
            Set_DAC_Target(DAC_CRUISE_VALUE);
            Apply_Trimmed_PWM(CAL_PWM_BASE_80, CAL_PWM_BASE_80, TRUE);
            cal_state = CAL_STATE_TRIM_DRIVE_FWD;
            break;

        case CAL_STATE_TRIM_DRIVE_FWD:
            Apply_Trimmed_PWM(CAL_PWM_BASE_80, CAL_PWM_BASE_80, TRUE);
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
                Apply_Trimmed_PWM(CAL_PWM_BASE_80, CAL_PWM_BASE_80, FALSE);
                cal_state = CAL_STATE_TRIM_DRIVE_REV;
            }
            break;

        case CAL_STATE_TRIM_DRIVE_REV:
            Apply_Trimmed_PWM(CAL_PWM_BASE_80, CAL_PWM_BASE_80, FALSE);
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
                // Adjust trim multiplier:
                // If heading_error > 0 (drifted right/CW), left wheel is faster -> reduce Left trim
                // If heading_error < 0 (drifted left/CCW), right wheel is faster -> reduce Right trim
                int delta_trim = trim_heading_error * 12; // ~1.2% adjustment per degree
                if (delta_trim > 60)  delta_trim = 60;
                if (delta_trim < -60) delta_trim = -60;

                if (delta_trim > 0)
                {
                    if (car_cal.pwm_trim_left > (unsigned int)delta_trim + 500)
                    {
                        car_cal.pwm_trim_left -= (unsigned int)delta_trim;
                    }
                }
                else
                {
                    if (car_cal.pwm_trim_right > (unsigned int)(-delta_trim) + 500)
                    {
                        car_cal.pwm_trim_right -= (unsigned int)(-delta_trim);
                    }
                }
                // Normalize base back to 1000 if both dropped
                if (car_cal.pwm_trim_left < 1000 && car_cal.pwm_trim_right < 1000)
                {
                    unsigned int boost = (car_cal.pwm_trim_left > car_cal.pwm_trim_right) ?
                                         (1000 - car_cal.pwm_trim_left) :
                                         (1000 - car_cal.pwm_trim_right);
                    car_cal.pwm_trim_left += boost;
                    car_cal.pwm_trim_right += boost;
                }

                cal_state = CAL_STATE_TRIM_INIT;
            }
            break;

        case CAL_STATE_TRIM_DONE:
            Cal_Puts("\r\n========================================\r\n");
            Cal_Puts("  STRAIGHT-LINE TRIM OPTIMIZATION COMPLETE\r\n");
            Cal_Puts("========================================\r\n");
            Cal_Puts("FINAL TRIM L:");
            Serial_Print_Hex_Word(car_cal.pwm_trim_left);
            Cal_Puts(" R:");
            Serial_Print_Hex_Word(car_cal.pwm_trim_right);
            Cal_Puts("\r\n\r\nRecommended defines for macros.h / calibration.h:\r\n");
            Cal_Puts("#define DEFAULT_PWM_TRIM_LEFT   (");
            Serial_Print_Hex_Word(car_cal.pwm_trim_left);
            Cal_Puts(")\r\n#define DEFAULT_PWM_TRIM_RIGHT  (");
            Serial_Print_Hex_Word(car_cal.pwm_trim_right);
            Cal_Puts(")\r\n");
            Stop_Calibration();
            break;

        //----------------------------------------------------------------------
        // Precision Angle Turn (Closed-Loop BNO055)
        //----------------------------------------------------------------------
        case CAL_STATE_TURN_INIT:
            Set_DAC_Target(DAC_CRUISE_VALUE);
            cal_state = CAL_STATE_TURN_RUNNING;
            break;

        case CAL_STATE_TURN_RUNNING:
            cur_err = PID_Compute_Heading_Error(turn_target_heading, heading);
            if (cur_err > -TURN_DEADBAND_DEG && cur_err < TURN_DEADBAND_DEG)
            {
                All_Motors_Off();
                cal_state = CAL_STATE_TURN_DONE;
            }
            else
            {
                unsigned int turn_pwm;
                int abs_err = (cur_err < 0) ? -cur_err : cur_err;
                if (abs_err > TURN_DECEL_ANGLE_DEG)
                {
                    turn_pwm = TURN_MAX_CRUISE_PWM;
                }
                else
                {
                    // Linear deceleration down to creep PWM
                    turn_pwm = TURN_CREEP_PWM + (unsigned int)(((unsigned long)(TURN_MAX_CRUISE_PWM - TURN_CREEP_PWM) * (unsigned long)abs_err) / TURN_DECEL_ANGLE_DEG);
                }

                if (cur_err > 0)
                {
                    // Clockwise
                    Spin_Clockwise(turn_pwm, turn_pwm);
                }
                else
                {
                    // Counterclockwise
                    Spin_Counterclockwise(turn_pwm, turn_pwm);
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
                int p_adj = cur_err * 80; // Proportional steer correction
                int pwm_l = (int)CAL_PWM_BASE_80 + p_adj;
                int pwm_r = (int)CAL_PWM_BASE_80 - p_adj;
                if (pwm_l < 0) pwm_l = 0;
                if (pwm_r < 0) pwm_r = 0;
                Apply_Trimmed_PWM((unsigned int)pwm_l, (unsigned int)pwm_r, TRUE);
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
            Apply_Trimmed_PWM(CAL_PWM_BASE_50, CAL_PWM_BASE_50, TRUE);
            cal_state = CAL_STATE_TOF_TEST_APPROACH;
            break;

        case CAL_STATE_TOF_TEST_APPROACH:
            Apply_Trimmed_PWM(CAL_PWM_BASE_50, CAL_PWM_BASE_50, TRUE);
            if (cal_sub_timer >= dist_target_ticks)
            {
                All_Motors_Off();
                cal_state = CAL_STATE_TOF_TEST_DONE;
            }
            break;

        case CAL_STATE_TOF_TEST_DONE:
            __delay_cycles(400000); // 50ms settle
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
