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
#define DEFAULT_DAC_VMIN_LEFT        (1950)  // Empirically discovered left motor breakaway DAC count (~4.65V)
#endif

#ifndef DEFAULT_DAC_VMIN_RIGHT
#define DEFAULT_DAC_VMIN_RIGHT       (1850)  // Empirically discovered right motor breakaway DAC count (~4.85V)
#endif

#ifndef DEFAULT_TRIM_FAST_LEFT
#define DEFAULT_TRIM_FAST_LEFT       (25)    // Fast speed left motor trim
#endif

#ifndef DEFAULT_TRIM_FAST_RIGHT
#define DEFAULT_TRIM_FAST_RIGHT      (49)    // Fast speed right motor trim
#endif

#ifndef DEFAULT_TRIM_MED_LEFT
#define DEFAULT_TRIM_MED_LEFT        (25)    // Medium speed left motor trim
#endif

#ifndef DEFAULT_TRIM_MED_RIGHT
#define DEFAULT_TRIM_MED_RIGHT       (49)    // Medium speed right motor trim
#endif

#ifndef DEFAULT_TRIM_SLOW_LEFT
#define DEFAULT_TRIM_SLOW_LEFT       (25)    // Slow speed left motor trim
#endif

#ifndef DEFAULT_TRIM_SLOW_RIGHT
#define DEFAULT_TRIM_SLOW_RIGHT      (49)    // Slow speed right motor trim
#endif

#ifndef DEFAULT_PWM_TRIM_LEFT
#define DEFAULT_PWM_TRIM_LEFT        (DEFAULT_TRIM_FAST_LEFT)
#endif

#ifndef DEFAULT_PWM_TRIM_RIGHT
#define DEFAULT_PWM_TRIM_RIGHT       (DEFAULT_TRIM_FAST_RIGHT)
#endif

#ifndef DEFAULT_CRAWL_TRIM_LEFT
#define DEFAULT_CRAWL_TRIM_LEFT      (DEFAULT_TRIM_SLOW_LEFT)
#endif

#ifndef DEFAULT_CRAWL_TRIM_RIGHT
#define DEFAULT_CRAWL_TRIM_RIGHT     (DEFAULT_TRIM_SLOW_RIGHT)
#endif

#ifndef DEFAULT_TURN_DECEL_DEG
#define DEFAULT_TURN_DECEL_DEG       (25)    // Braking lead angle in degrees for full speed turn
#endif

#ifndef DEFAULT_FLOW_COUNTS_PER_CM
#define DEFAULT_FLOW_COUNTS_PER_CM   (800)   // Empirically discovered ~800 counts/cm on carpet
#endif

#ifndef DEFAULT_TOF_OFFSET_MM
#define DEFAULT_TOF_OFFSET_MM        (6)     // Empirically discovered +6mm sensor standoff offset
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
#define TURN_DEADBAND_DEG            (2)     // Stop/snub trigger threshold (+/- 2 deg)
#define TURN_SETTLE_TOL_DEG          (2)     // Post-settle overshoot tolerance (+/- 2 deg)
#define TURN_SETTLE_TICKS            (20)    // 100ms stationary settle before error check
#define TURN_MAX_CORR_ATTEMPTS       (2)     // Max overshoot micro-correction passes
#define CAL_PRE_START_TICKS          (300)   // 1.5s hands-off delay after button press

// Unified Speed Tier System (all DAC voltages derived dynamically from Vmin)
typedef enum {
    SPEED_TIER_CRAWL = 0, // Minimum guaranteed motion over caster/wheel stiction
    SPEED_TIER_SLOW  = 1, // Controlled slow speed (strictly above breakaway)
    SPEED_TIER_MED   = 2, // Default cruise speed
    SPEED_TIER_FAST  = 3  // High-speed sprint / calibration fast sweep
} Cal_Speed_Tier_t;

// Unified 2-Phase Self-Correcting Turn Session
typedef enum {
    TURN_PHASE_SPIN = 0,
    TURN_PHASE_SNUB,
    TURN_PHASE_SETTLE,
    TURN_PHASE_CORRECT,
    TURN_PHASE_DONE
} Cal_Turn_Phase_t;

typedef struct {
    Cal_Turn_Phase_t phase;
    int              target_heading;
    int              rotated_deg;
    int              last_heading;
    unsigned char    direct_lock;
    unsigned int     phase_ticks;
    unsigned char    snub_ticks_target;
    unsigned char    snub_cw;
    unsigned char    corr_attempts;
    unsigned int     total_ticks;
    unsigned int     timeout_ticks;
    int              first_settle_err;
    int              final_err_deg;
} Cal_Turn_Session_t;

// Calibration State Machine Identifiers
typedef enum {
    CAL_STATE_IDLE = 0,
    CAL_STATE_PRE_START_DELAY,
    CAL_STATE_VMIN_INIT,
    CAL_STATE_VMIN_RAMP_LEFT,
    CAL_STATE_VMIN_HOLD_LEFT,
    CAL_STATE_VMIN_PAUSE,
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
    CAL_STATE_SHAPE_HEART_LEG1_INIT,
    CAL_STATE_SHAPE_HEART_LEG1_RUN,
    CAL_STATE_SHAPE_HEART_ARC1_INIT,
    CAL_STATE_SHAPE_HEART_ARC1_RUN,
    CAL_STATE_SHAPE_HEART_CLEFT_INIT,
    CAL_STATE_SHAPE_HEART_CLEFT_RUN,
    CAL_STATE_SHAPE_HEART_ARC2_INIT,
    CAL_STATE_SHAPE_HEART_ARC2_RUN,
    CAL_STATE_SHAPE_HEART_LEG2_INIT,
    CAL_STATE_SHAPE_HEART_LEG2_RUN,
    CAL_STATE_SHAPE_CIRCLE_INIT,
    CAL_STATE_SHAPE_CIRCLE_RUN,
    CAL_STATE_SHAPE_DONE,
    CAL_STATE_ROOMBA_INIT,
    CAL_STATE_ROOMBA_DRIVE,
    CAL_STATE_ROOMBA_WALL_PAUSE,
    CAL_STATE_ROOMBA_REVERSE,
    CAL_STATE_ROOMBA_TURN_INIT,
    CAL_STATE_ROOMBA_TURN_RUN,
    CAL_STATE_CRAWL_INIT,
    CAL_STATE_CRAWL_VMIN_LEFT,
    CAL_STATE_CRAWL_VMIN_HOLD_L,
    CAL_STATE_CRAWL_VMIN_PAUSE,
    CAL_STATE_CRAWL_VMIN_RIGHT,
    CAL_STATE_CRAWL_VMIN_HOLD_R,
    CAL_STATE_CRAWL_DRIVE_FWD,
    CAL_STATE_CRAWL_PAUSE_REV,
    CAL_STATE_CRAWL_DRIVE_REV,
    CAL_STATE_CRAWL_EVALUATE,
    CAL_STATE_CRAWL_DONE,
    CAL_STATE_SPIN360_RUN_INIT,
    CAL_STATE_SPIN360_RUN,
    CAL_STATE_SPIN360_PAUSE,
    CAL_STATE_SPIN360_DONE,
    CAL_STATE_WALL_SCAN_INIT,
    CAL_STATE_WALL_SCAN_RUN,
    CAL_STATE_WALL_ALIGN,
    CAL_STATE_WALL_APPROACH,
    CAL_STATE_WALL_CONTACT_PAUSE,
    CAL_STATE_STEP_BACK_DRIVE,
    CAL_STATE_STEP_BACK_PAUSE,
    CAL_STATE_STEP_BACK_DONE,
    CAL_STATE_SHUTTLE_FWD_INIT,
    CAL_STATE_SHUTTLE_FWD_RUN,
    CAL_STATE_SHUTTLE_PAUSE,
    CAL_STATE_SHUTTLE_REV_INIT,
    CAL_STATE_SHUTTLE_REV_RUN,
    CAL_STATE_SHUTTLE_DONE,
    CAL_STATE_SUITE_INIT,
    CAL_STATE_SUITE_VMIN_L_RUN,
    CAL_STATE_SUITE_VMIN_L_HOLD,
    CAL_STATE_SUITE_VMIN_PAUSE,
    CAL_STATE_SUITE_VMIN_R_RUN,
    CAL_STATE_SUITE_VMIN_R_HOLD,
    CAL_STATE_SUITE_SCAN_INIT,
    CAL_STATE_SUITE_SCAN_RUN,
    CAL_STATE_SUITE_SCAN_ALIGN,
    CAL_STATE_SUITE_FAST_7CM_INIT,
    CAL_STATE_SUITE_FAST_7CM_FWD,
    CAL_STATE_SUITE_FAST_7CM_PAUSE,
    CAL_STATE_SUITE_FAST_7CM_REV,
    CAL_STATE_SUITE_FAST_18CM_INIT,
    CAL_STATE_SUITE_FAST_18CM_FWD,
    CAL_STATE_SUITE_FAST_18CM_PAUSE,
    CAL_STATE_SUITE_FAST_18CM_REV,
    CAL_STATE_SUITE_MED_18CM_INIT,
    CAL_STATE_SUITE_MED_18CM_FWD,
    CAL_STATE_SUITE_MED_18CM_PAUSE,
    CAL_STATE_SUITE_MED_18CM_REV,
    CAL_STATE_SUITE_SLOW_18CM_INIT,
    CAL_STATE_SUITE_SLOW_18CM_FWD,
    CAL_STATE_SUITE_SLOW_18CM_PAUSE,
    CAL_STATE_SUITE_SLOW_18CM_REV,
    CAL_STATE_SUITE_EVAL,
    CAL_STATE_SUITE_DONE,
    CAL_STATE_ADAPT_TURN_INIT,
    CAL_STATE_ADAPT_TURN_RUN,
    CAL_STATE_ADAPT_TURN_PAUSE,
    CAL_STATE_ADAPT_TURN_DONE,
    CAL_STATE_SLALOM_INIT,
    CAL_STATE_SLALOM_DRIVE,
    CAL_STATE_SLALOM_AVOID_TURN,
    CAL_STATE_SLALOM_AVOID_FWD,
    CAL_STATE_SLALOM_AVOID_RETURN,
    CAL_STATE_SLALOM_LINE_REV,
    CAL_STATE_SLALOM_LINE_TURN,
    CAL_STATE_ROOMBA_MAP_INIT,
    CAL_STATE_ROOMBA_MAP_DRIVE,
    CAL_STATE_ROOMBA_MAP_WALL_PAUSE,
    CAL_STATE_ROOMBA_MAP_REVERSE,
    CAL_STATE_ROOMBA_MAP_TURN_INIT,
    CAL_STATE_ROOMBA_MAP_TURN_RUN,
    CAL_STATE_ROOMBA_MAP_DONE,
    CAL_STATE_MASTER_AUTO
} Cal_State_t;

// Vehicle Active Calibration Structure
typedef struct {
    unsigned int dac_vmin_left;
    unsigned int dac_vmin_right;
    unsigned int trim_fast_left;
    unsigned int trim_fast_right;
    unsigned int trim_med_left;
    unsigned int trim_med_right;
    unsigned int trim_slow_left;
    unsigned int trim_slow_right;
    unsigned int pwm_trim_left;
    unsigned int pwm_trim_right;
    unsigned int crawl_trim_left;
    unsigned int crawl_trim_right;
    unsigned int flow_counts_per_cm;
    int          tof_offset_mm;
    int          turn_decel_deg;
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
    unsigned int circle_accum_deg;    // Integrated rotation degrees (0..360) of Arc
    unsigned int roomba_bump_count;   // Total wall bumps in Roomba mode
    unsigned int roomba_current_dac;  // Live randomized DAC motor speed in Roomba mode
    unsigned int crawl_duration_sec;  // Current crawl pass duration (2, 3, 4...)
    int          crawl_heading_drift; // Measured heading drift in crawl pass
    unsigned int spin_run_index;      // 360 spin run index (1..3)
    long         spin_flow_mag;       // Optical flow magnitude for current/last spin
    unsigned int step_index;          // Current step index (1..4)
    unsigned int step_tof_mm;         // Held ToF reading at step pause
    long         step_flow_y;         // Held Flow Y count at step pause
    unsigned int pre_start_ticks_left;// Countdown ticks remaining in pre-start delay
    Cal_State_t  pre_start_next_state;// Target state once pre-start delay completes
} Cal_Display_Snapshot_t;

void Get_Cal_Display_Snapshot(Cal_Display_Snapshot_t *out);

//------------------------------------------------------------------------------
// Unified Speed, Steering & Self-Correcting Turn Helpers
//------------------------------------------------------------------------------
unsigned int Cal_Get_Vmin_Effective(void);
unsigned int Cal_Get_Speed_DAC(Cal_Speed_Tier_t tier);
void Cal_Get_Tier_Trim(Cal_Speed_Tier_t tier, unsigned int *trim_l, unsigned int *trim_r);
void Cal_Drive_Straight_OpenLoop(Cal_Speed_Tier_t tier, unsigned char is_forward);
void Cal_Reset_Straight_PID(int target_heading);
void Cal_Drive_Straight_Locked(Cal_Speed_Tier_t tier, int target_heading, int cur_heading, int yaw_rate, unsigned char is_forward);
void Cal_Turn_Start(Cal_Turn_Session_t *s, int start_heading, int delta_deg, unsigned char direct_lock, unsigned int timeout_ticks);
unsigned char Cal_Turn_Step(Cal_Turn_Session_t *s, int cur_heading, int yaw_rate, unsigned int elapsed_ticks);
unsigned char Is_Calibration_Finished_Hold(void);
unsigned char Cal_Accessed_I2C_This_Tick(void);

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
void Start_Shape_Heart(unsigned char target_serial_port);
void Start_Shape_Circle(unsigned char target_serial_port);
void Start_Roomba(unsigned char target_serial_port);
void Stop_Roomba(void);
unsigned char Is_Roomba_Active(void);
void Run_Calibration_Tick(void);
unsigned char Is_Calibration_Active(void);
void Stop_Calibration(void);
void Start_Crawl_Calibration(unsigned char target_serial_port);
void Start_Flow_Spin_Test(unsigned char target_serial_port);
void Start_Flow_Step_Test(unsigned char target_serial_port);
void Start_Flow_15cm_Shuttle(unsigned char target_serial_port);
void Start_Motor_Suite(unsigned char target_serial_port);
void Start_Adaptive_Turn_Cal(unsigned char target_serial_port);
void Start_Slalom_Navigator(unsigned char target_serial_port);
void Start_Roomba_15s_Map(unsigned char target_serial_port);
void Step_Back_Next(void);
unsigned char Is_Step_Back_Paused(void);

#endif /* CALIBRATION_H_ */
