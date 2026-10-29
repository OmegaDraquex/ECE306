//==============================================================================
// File Name: test_modes.h
// Description: Function prototypes and state enumerations for the Project 8
//              Thumbwheel-selectable test modes:
//              Mode 1: IMU-Aided Smooth Circle & Lap Direction Tracking
//              Mode 2: Straight-Line Multi-Speed Calibrator
//              Mode 3: Live Minimum Motion Speed & Stiction Calibrator
//              Mode 6: Precision Agility & Stunt Showcase
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#ifndef TEST_MODES_H_
#define TEST_MODES_H_

#include "msp430.h"

// Thumbwheel Mode Selection Enums
#define TEST_MODE_PROJECT_8         (0) // Mode 0: Project 8 Serial Comm (AD2 10-Char Echo, Dynamic Baud)
#define TEST_MODE_HW_8              (1) // Mode 1: Homework 8 Serial Loopback (2.0s Timed "NCSU  #1", Relay)
#define TEST_MODE_IMU_DIAG          (2) // Mode 2: Live IMU Telemetry Diagnostic (Heading, Yaw, Calib)
#define TEST_MODE_CIRCLE_IMU        (3) // Mode 3: IMU Smooth Circle & Inscribed Polygon
#define TEST_MODE_STRAIGHT_CALIB    (4) // Mode 4: Multi-Speed Straight Calibrator
#define TEST_MODE_VOLTAGE_CALIB     (5) // Mode 5: Minimum Speed & Stiction Calibrator
#define TEST_MODE_TURNTABLE         (6) // Mode 6: Precision Angle Turntable (90/180/360)
#define TEST_MODE_FIGURE8           (7) // Mode 7: Autonomous Closed-Loop Figure-8
#define TEST_MODE_AGILITY_SHOWCASE  (8) // Mode 8: Precision Agility & Stunt Showcase
#define TEST_MODE_TOF_DIAG          (9) // Mode 9: VL53L0X Time-of-Flight Live Distance & Diagnostics
#define TEST_MODE_FLOW_DIAG         (10)// Mode 10: PMW3901 Optical Flow (X,Y) Live Odometry

// Thumbwheel ADC threshold boundaries (0..1023 divided into 11 divisions ~93 counts each)
#define THUMB_MODE_0_MAX            (93)
#define THUMB_MODE_1_MAX            (186)
#define THUMB_MODE_2_MAX            (279)
#define THUMB_MODE_3_MAX            (372)
#define THUMB_MODE_4_MAX            (465)
#define THUMB_MODE_5_MAX            (558)
#define THUMB_MODE_6_MAX            (651)
#define THUMB_MODE_7_MAX            (744)
#define THUMB_MODE_8_MAX            (837)
#define THUMB_MODE_9_MAX            (930)

// Straight Calibration Sub-Speeds
#define STRAIGHT_SPEED_LOW          (1)
#define STRAIGHT_SPEED_MED          (2)
#define STRAIGHT_SPEED_HIGH         (3)
#define STRAIGHT_SPEED_REPORT       (4)

// Mode 2 Discrete 3-Pass Auto-Calibration Constants
// Runs 3 discrete 3.0s straight bursts starting from 0 trim:
//   Pass 1 (3.0s, Trim=0) -> 0.8s Pause + Compute Trim ->
//   Pass 2 (3.0s, Adjusted Trim) -> 0.8s Pause + Refine Trim ->
//   Pass 3 (3.0s, Final Trim) -> Halt & Display L/R Trim Result
#define STRAIGHT_PASS_RUN_TICKS     (600)  // 3.0 seconds per discrete pass (600 * 5ms)
#define STRAIGHT_PASS_PAUSE_TICKS   (160)  // 0.8 seconds pause between passes (160 * 5ms)
#define STRAIGHT_TOTAL_PASSES       (3)    // 3 discrete passes per calibration

#define MODE2_STATE_IDLE            (0)
#define MODE2_STATE_RUN_PASS        (1)
#define MODE2_STATE_PAUSE_ADJUST    (2)
#define MODE2_STATE_DONE            (3)

// Mode 1 Inscribed Polygon Navigation States (Reuses P7 Front-End)
#define MODE1_STATE_WAIT_START      (0) // Startup pause
#define MODE1_STATE_INTERCEPT       (1) // Intercept black line from course origin
#define MODE1_STATE_BRAKE_PULSE     (2) // Dead-time brake
#define MODE1_STATE_WAIT_AT_LINE    (3) // Line arrival pause
#define MODE1_STATE_TURNING_INIT    (4) // Initial turn onto tangent
#define MODE1_STATE_STEP_OUTER      (5) // Alternating outer-wheel step
#define MODE1_STATE_STEP_INNER      (6) // Alternating inner-wheel step
#define MODE1_STATE_TANGENT_VERIFY  (7) // 100% verified tangent lock before circle lap
#define MODE1_STATE_CIRCLE_LAP1     (8) // Smooth line following for 360 deg
#define MODE1_STATE_ENTRY_TURN      (9) // Inward turn from circle tangent (180/n)
#define MODE1_STATE_CHORD_DRIVE     (10) // Closed-loop straight chord across circle
#define MODE1_STATE_VERTEX_TURN     (11) // Pivot turn at circle perimeter (360/n)
#define MODE1_STATE_COMPLETE        (12) // Finished all n sides, halt

// Mode 3 Minimum Speed / Stiction Calibrator States
#define MIN_SPD_STATE_IDLE          (0)
#define MIN_SPD_STATE_DELAY_LEFT    (1)
#define MIN_SPD_STATE_RAMP_LEFT     (2)
#define MIN_SPD_STATE_PAUSE_RIGHT   (3)
#define MIN_SPD_STATE_DELAY_RIGHT   (4)
#define MIN_SPD_STATE_RAMP_RIGHT    (5)
#define MIN_SPD_STATE_FOUND         (6)
#define MIN_SPD_STATE_TESTING_PULSE (7)
#define MIN_SPD_STATE_SAVED         (8)

// Mode 4 Turntable Target Angle Indices
#define TURNTABLE_IDX_90            (0)
#define TURNTABLE_IDX_180           (1)
#define TURNTABLE_IDX_360           (2)
#define TURNTABLE_MAX_IDX           (2)

// Mode 5 Figure-8 States
#define FIG8_CW_CIRCLE              (0)
#define FIG8_CROSSOVER              (1)
#define FIG8_CCW_CIRCLE             (2)
#define FIG8_COMPLETE               (3)

// Function prototypes
unsigned char Get_Selected_Test_Mode(void);
void Start_Selected_Test_Mode(void);
void Run_Selected_Test_Mode(void);
void Stop_Active_Test_Mode(void);

void Start_Test_Mode_0_Diag(void);
void Run_Test_Mode_0_Diag(void);

void Start_Test_Mode_1_IMU_Circle(void);
void Run_Test_Mode_1_IMU_Circle(void);
void Cycle_Mode1_Shape(void);

void Start_Test_Mode_2_Straight(void);
void Run_Test_Mode_2_Straight(void);

void Start_Test_Mode_3_Voltage(void);
void Run_Test_Mode_3_Voltage(void);

void Start_Test_Mode_4_Turntable(void);
void Run_Test_Mode_4_Turntable(void);
void Cycle_Turntable_Angle(void);

void Start_Test_Mode_5_Figure8(void);
void Run_Test_Mode_5_Figure8(void);

void Start_Test_Mode_6_Showcase(void);
void Run_Test_Mode_6_Showcase(void);

void Start_Test_Mode_7_TOF(void);
void Run_Test_Mode_7_TOF(void);

void Start_Test_Mode_8_Flow(void);
void Run_Test_Mode_8_Flow(void);

void Test_Modes_Process_Display(void);

extern unsigned char current_test_mode;
extern unsigned char test_mode_running;
extern unsigned char mode2_cal_state;
extern unsigned char mode2_pass_num;
extern int mode2_current_trim;
extern unsigned int straight_calib_speed_idx;
extern unsigned int trim_low_val;
extern char trim_low_side;
extern unsigned int trim_med_val;
extern char trim_med_side;
extern unsigned int trim_high_val;
extern char trim_high_side;
extern unsigned int min_spd_cal_state;
extern unsigned int min_motion_dac_count;
extern unsigned int min_dac_left;
extern unsigned int min_dac_right;
extern unsigned int min_cal_current_dac;
extern unsigned int min_cal_step_timer;
extern unsigned int mode_start_delay_timer;
extern unsigned char mode_in_start_delay;
extern unsigned int turntable_angle_idx;
extern unsigned int turntable_target_deg;
extern unsigned int figure8_state;
extern unsigned int showcase_stage;
extern unsigned int mode1_shape_idx;
extern unsigned int mode1_state;
extern unsigned int mode1_side_count;

#endif /* TEST_MODES_H_ */
