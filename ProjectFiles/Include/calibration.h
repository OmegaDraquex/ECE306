//==============================================================================
// File Name: calibration.h
// Description: Header file for vehicle motor minimum voltage (Vmin) discovery,
//              straight-line PWM trim optimization, precision heading turns,
//              and obstacle ToF accuracy calibration for MSP430FR2355.
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+ / TI CGT MSP430 v21.6+
//==============================================================================

#ifndef CALIBRATION_H_
#define CALIBRATION_H_

#include "msp430.h"

//------------------------------------------------------------------------------
// Factory Calibration Defaults (macros.h fallback values)
// Higher DAC count = Lower motor rail voltage (2725 is ~2.0V, 1200 is ~6.2V)
//------------------------------------------------------------------------------
#ifndef DEFAULT_DAC_VMIN_LEFT
#define DEFAULT_DAC_VMIN_LEFT        (2550)  // Default left motor breakaway DAC count
#endif

#ifndef DEFAULT_DAC_VMIN_RIGHT
#define DEFAULT_DAC_VMIN_RIGHT       (2550)  // Default right motor breakaway DAC count
#endif

#ifndef DEFAULT_PWM_TRIM_LEFT
#define DEFAULT_PWM_TRIM_LEFT        (0)     // Left motor trim subtraction (PWM_FULL - trim_l)
#endif

#ifndef DEFAULT_PWM_TRIM_RIGHT
#define DEFAULT_PWM_TRIM_RIGHT       (49)    // Right motor trim subtraction (PWM_FULL - trim_r)
#endif

// Base PWM duty values (Timer B3 CCR registers, period = PWM_PERIOD = 1000)
// PWM IS NEVER USED FOR SPEED CONTROL. SPEED IS CONTROLLED BY SAC3 12-BIT DAC.
#define CAL_PWM_FULL                 (PWM_FULL)

// Breakaway detection threshold for BNO055 Z-axis gyro
#define VMIN_BREAKAWAY_DPS_THRESH    (2)     // 2 deg/sec yaw rate triggers breakaway
#define VMIN_SAMPLE_HOLD_TICKS       (30)    // 150ms post-breakaway drive before full stop (30 * 5ms)
#define VMIN_RAMP_STEP_TICKS         (20)    // 100ms per DAC voltage ramp step (20 * 5ms)
#define VMIN_RAMP_DAC_DELTA          (25)    // Decrease DAC count by 25 (~0.05V step increase)

// Straight-Line Trim Convergence Limits
#define TRIM_MAX_ITERATIONS          (5)     // Max forward/reverse cycles before termination
#define TRIM_CONVERGED_DEG_TOL       (1)     // Converged if |heading_drift| <= 1.0 deg
#define TRIM_FORWARD_TICKS           (400)   // 2.0 seconds forward (400 * 5ms) - nominal floor drive
#define TRIM_REVERSE_TICKS           (400)   // 2.0 seconds reverse (400 * 5ms) - exact debt payback
#define TRIM_DEADTIME_TICKS          (10)    // 50ms stop between forward and reverse
#define TOF_COLLISION_ABORT_MM       (150)   // 150mm safety threshold for wall abort

// Precision Turn Parameters
#define TURN_DECEL_ANGLE_DEG         (25)    // Begin deceleration when within 25 degrees
#define TURN_DEADBAND_DEG            (2)     // Stop within +/- 2 degrees

// Calibration State Machine Identifiers
typedef enum {
    CAL_STATE_IDLE = 0,
    CAL_STATE_VMIN_INIT,
    CAL_STATE_VMIN_RAMP_LEFT,
    CAL_STATE_VMIN_HOLD_LEFT,
    CAL_STATE_VMIN_RAMP_RIGHT,
    CAL_STATE_VMIN_HOLD_RIGHT,
    CAL_STATE_VMIN_DONE,
    CAL_STATE_SCAN360_INIT,
    CAL_STATE_SCAN360_RUN,
    CAL_STATE_SCAN360_ALIGN,
    CAL_STATE_TRIM_INIT,
    CAL_STATE_TRIM_DRIVE_FWD,
    CAL_STATE_TRIM_PAUSE_REV,
    CAL_STATE_TRIM_DRIVE_REV,
    CAL_STATE_TRIM_EVALUATE,
    CAL_STATE_TRIM_SETTLE,
    CAL_STATE_TRIM_DONE,
    CAL_STATE_TURN_INIT,
    CAL_STATE_TURN_RUNNING,
    CAL_STATE_TURN_DONE,
    CAL_STATE_DIST_INIT,
    CAL_STATE_DIST_RUNNING,
    CAL_STATE_DIST_DONE,
    CAL_STATE_TOF_TEST_INIT,
    CAL_STATE_TOF_TEST_APPROACH,
    CAL_STATE_TOF_TEST_DONE,
    CAL_STATE_SHAPE_SQUARE_LEG_INIT,
    CAL_STATE_SHAPE_SQUARE_LEG_RUN,
    CAL_STATE_SHAPE_SQUARE_LEG_HALT,
    CAL_STATE_SHAPE_SQUARE_TURN_INIT,
    CAL_STATE_SHAPE_SQUARE_TURN_RUN,
    CAL_STATE_SHAPE_CIRCLE_INIT,
    CAL_STATE_SHAPE_CIRCLE_RUN,
    CAL_STATE_SHAPE_DONE,
    CAL_STATE_MASTER_AUTO
} Cal_State_t;

// Vehicle Active Calibration Structure
typedef struct {
    unsigned int dac_vmin_left;
    unsigned int dac_vmin_right;
    unsigned int pwm_trim_left;
    unsigned int pwm_trim_right;
    unsigned int flow_counts_per_cm;
    int          tof_offset_mm;
} Vehicle_Calibration_t;

extern Vehicle_Calibration_t car_cal;
extern volatile Cal_State_t cal_state;

//------------------------------------------------------------------------------
// Cal_Display_Snapshot_t: Read-only view of calibration internals for the
// LCD telemetry overlay. Filled by Get_Cal_Display_Snapshot() every display
// tick. All fields are 16-bit or less so reads are single-instruction atomic
// on the MSP430 16-bit core.
//------------------------------------------------------------------------------
typedef struct {
    int          scan_best_heading;   // Best open-corridor heading (degrees)
    unsigned int scan_max_dist_mm;    // Maximum clear-path ToF distance found so far
    int          turn_target_heading; // Active closed-loop turn target heading
    int          trim_heading_error;  // Straight-line drift error after last trim run
    unsigned int shape_leg;           // Current leg (0..3) of Square
    unsigned int circle_accum_deg;    // Integrated rotation degrees (0..360) of Circle
} Cal_Display_Snapshot_t;

void Get_Cal_Display_Snapshot(Cal_Display_Snapshot_t *out);

//------------------------------------------------------------------------------
// Calibration Function Prototypes
//------------------------------------------------------------------------------
void Init_Vehicle_Calibration(void);
void Save_Vehicle_Calibration_To_FRAM(void);
void Start_Vmin_Discovery(unsigned char target_serial_port);
void Start_Scan360_Clear_Path(unsigned char target_serial_port);
void Start_Straight_Trim(unsigned char target_serial_port, unsigned int speed_pct);
void Start_Precision_Turn(unsigned char target_serial_port, int target_delta_deg);
void Start_Precision_Distance(unsigned char target_serial_port, unsigned int distance_cm, unsigned int speed_pct);
void Start_ToF_Obstacle_Test(unsigned char target_serial_port);
void Start_Master_Autonomous_Calibration(unsigned char target_serial_port);
void Start_Shape_Square(unsigned char target_serial_port);
void Start_Shape_Circle(unsigned char target_serial_port);
void Run_Calibration_Tick(void);
unsigned char Is_Calibration_Active(void);
void Stop_Calibration(void);

#endif /* CALIBRATION_H_ */
