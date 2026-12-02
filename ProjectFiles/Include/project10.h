//==============================================================================
// File Name: project10.h
// Description: ECE 306 Project 10 definitions, demo phase & autonomous
//              black-line state machine enumerations, non-magic-number timing
//              and navigation constants, and public API prototypes.
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+ / TI CGT MSP430 v21.6+
//==============================================================================

#ifndef PROJECT10_H_
#define PROJECT10_H_

//------------------------------------------------------------------------------
// Project 10 Course Demonstration Phases (Band 0 / Mode 0)
//------------------------------------------------------------------------------
typedef enum {
    P10_PHASE_WIFI_BOOT = 0,    // Shows Wi-Fi SSID & split IPv4 address
    P10_PHASE_WAITING_INPUT,    // Shows "Waiting / for input" + split IPv4
    P10_PHASE_IOT_ACTIVE,       // Pads 1-8: "Arrived 0X" / IP / cmd + secs
    P10_PHASE_BL_ACTIVE,        // Autonomous Black Line: stage / IP / cmd + secs
    P10_PHASE_BL_COMPLETE       // Final completion screen with frozen total time
} P10_Phase_t;

//------------------------------------------------------------------------------
// Autonomous Black-Line Public Stage Codes (reported in #TEL B=<stage>)
//------------------------------------------------------------------------------
typedef enum {
    BL_STAGE_NONE = 0,
    BL_STAGE_START,             // " BL Start " - Pad 8 exit & approach
    BL_STAGE_INTERCEPT,         // "Intercept " - Black line hit (12s pause)
    BL_STAGE_TURN,              // " BL Turn  " - Tangent alignment (12s pause)
    BL_STAGE_TRAVEL,            // "BL Travel " - Following line into circle
    BL_STAGE_CIRCLE,            // "BL Circle " - Circle pause & 2+ lap tracking
    BL_STAGE_EXIT,              // " BL Exit  " - Outward 90-deg turn & >2ft exit
    BL_STAGE_STOP               // " BL Stop  " - Course finished & stopped
} P10_BL_Stage_t;

//------------------------------------------------------------------------------
// Internal Autonomous Black-Line State Machine States
//------------------------------------------------------------------------------
typedef enum {
    BL_STATE_IDLE = 0,
    BL_STATE_AIM_TURN,          // Initial IMU turn off Pad 8 toward left/right board
    BL_STATE_APPROACH,          // 9-DOF straight drive onto white board + line hit
    BL_STATE_INTERCEPT_BRAKE,   // H-bridge deadtime + slow backup if coasted past line
    BL_STATE_INTERCEPT_PAUSE,   // Mandatory 12.0s pause displaying "Intercept"
    BL_STATE_ALIGN_TURN,        // Slow spin onto black line tangent
    BL_STATE_TURN_PAUSE,        // Mandatory 12.0s pause displaying "BL Turn"
    BL_STATE_TRAVEL,            // 5-state IR line following from entry to circle
    BL_STATE_TRAVEL_RECOVER,    // Pad-8 CCW spin recovery if veering down right tail
    BL_STATE_CIRCLE_PAUSE,      // Mandatory 12.0s pause displaying "BL Circle"
    BL_STATE_CIRCLING,          // Closed-loop IR circling with 360-deg IMU lap count
    BL_STATE_EXIT_SETTLE,       // Clean motor arrest before 90-deg outward exit turn
    BL_STATE_EXIT_TURN,         // 90-deg IMU turn outward from circle & away from Pad 8
    BL_STATE_EXIT_DRIVE,        // 9-DOF locked straight drive >= 85 cm (> 2 ft)
    BL_STATE_DONE               // Stopped at end of course ("BL Stop")
} P10_BL_State_t;

//------------------------------------------------------------------------------
// Command Parameter Encodings & Navigation Limits (Zero Magic Numbers)
//------------------------------------------------------------------------------
// ^1234I<D0><D1><D2><D3> line turn direction modes
#define P10_BL_LINE_DIR_AUTO            (0U)
#define P10_BL_LINE_DIR_CW              (1U)
#define P10_BL_LINE_DIR_CCW             (2U)

// ^1234I... D0 encoding values (side + optional forced line direction)
#define P10_CMD_I_STRAIGHT_AUTO         (0U)
#define P10_CMD_I_LEFT_AUTO             (1U)
#define P10_CMD_I_RIGHT_AUTO            (2U)
#define P10_CMD_I_LEFT_CW               (3U)
#define P10_CMD_I_LEFT_CCW              (4U)
#define P10_CMD_I_RIGHT_CW              (5U)
#define P10_CMD_I_RIGHT_CCW             (6U)

// ^1234E000<X> exit turn direction overrides
#define P10_BL_EXIT_AUTO                (0U)
#define P10_BL_EXIT_LEFT                (1U)
#define P10_BL_EXIT_RIGHT               (2U)

// ^1234I... D3 blanking distance modes (cm)
#define P10_BL_BLANK_LAB_CM             (0U)
#define P10_BL_BLANK_PAD8_CM            (35U)
#define P10_BL_BLANK_FAR_CM             (50U)
#define P10_BL_BLANK_TICKS_PER_CM       (8U)    // Timeout fallback (~1.4s for 35cm)

// Autonomous Black-Line Timing & Thresholds (5 ms TB0CCR0 ticks)
#define P10_BL_PAUSE_TICKS              (1000U) // 5.0s TA verification pause (1000 * 5ms)
#define P10_BL_WHITE_CONFIRM_TICKS      (5U)    // 25ms both-white confirm on white board
#define P10_BL_BLACK_CONFIRM_TICKS      (2U)    // 10ms black line hit debounce
#define P10_BL_APPROACH_TIMEOUT_TICKS   (1600U) // 8.0s approach timeout safety
#define P10_BL_SMART_BRAKE_MAX_TICKS    (24U)   // 120ms max reverse creep onto tape
#define P10_BL_ALIGN_MIN_TICKS          (30U)   // 150ms minimum initial spin off tape
#define P10_BL_ALIGN_MIN_DEG            (15)    // Minimum align turn before locking
#define P10_BL_ALIGN_INNER_DEG          (30)    // Inner sensor black lock after 30 deg
#define P10_BL_ALIGN_MAX_DEG            (135)   // Maximum align sweep cap
#define P10_BL_ALIGN_PAD8_MIN_DEG       (25)    // Pad-8 min IMU rotation before align lock
#define P10_BL_ALIGN_PAD8_MAX_DEG       (95)    // Pad-8 max CW align cap (never turn around)
#define P10_BL_PAD8_BIAS_DEG            (35)    // Pad-8 travel CW heading to hug left edge at forks
#define P10_BL_PAD8_OFFLINE_LEFT_DEG    (70)    // Pad-8 travel offline spin favors CCW past +70 deg
#define P10_BL_PAD8_RIGHT_GUARD_DEG     (85)    // Pad-8 travel blocks gentle right veer past +85 deg
#define P10_BL_PAD8_RECOVER_DEG         (105)   // Pad-8 travel CW heading triggering CCW recovery
#define P10_BL_PAD8_RECOVER_MAX_ARC     (110)   // Skip recovery if monotone arc already >= 110 deg
#define P10_BL_RECOVER_LOCK_DEG         (20)    // Max rel_hdg to re-lock black line on CCW recovery
#define P10_BL_RECOVER_MIN_DEG          (-65)   // Stop CCW recovery spin by -65 deg (up right tail)
#define P10_BL_RECOVER_RIGHT_HANDOFF    (-35)   // Below -35 deg post-recovery, search right to circle
#define P10_BL_MAX_RECOVERIES           (2U)    // Cap travel angle recoveries per run
#define P10_BL_ALIGN_TIMEOUT_TICKS      (600U)  // 3.0s align safety timeout
#define P10_BL_ALIGN_STALL_TICKS        (20U)   // 100ms before bumping CRAWL -> SLOW
#define P10_BL_ALIGN_STALL_DPS          (5)     // Yaw rate threshold for spin stall
#define P10_BL_TRAVEL_MIN_TICKS         (800U)  // 4.0s min travel before circle check
#define P10_BL_CIRCLE_DETECT_DEG        (150)   // Monotone heading arc -> circle entry
#define P10_BL_SCURVE_REVERSE_DEG       (25)    // Reverse arc resetting S-curve tally
#define P10_BL_CIRCLE_FALLBACK_TICKS    (2400U) // 12.0s fallback if IMU unavailable
#define P10_BL_LAP_DEGREES              (360)   // Degrees per complete circle lap
#define P10_BL_CIRCLE_FLIP_DEG          (-90)   // Auto-flip threshold if circling wrong dir
#define P10_BL_MAX_LAP_DISPLAY          (99U)   // Clamp reported lap count
#define P10_BL_EXIT_SETTLE_TICKS        (20U)   // 100ms stationary settle pre-exit turn
#define P10_BL_EXIT_TURN_DEG            (90)    // Outward 90-deg turn off circle
#define P10_BL_TURN_TIMEOUT_TICKS       (700U)  // 3.5s closed-loop turn timeout
#define P10_BL_EXIT_DRIVE_CM            (85)    // ~2.8 ft away from circle (> 2 ft rule)
#define P10_BL_EXIT_MIN_TICKS           (160U)  // 0.80s min exit drive before optical flow stop
#define P10_BL_EXIT_DRIVE_TIMEOUT_TICKS (700U)  // 3.5s drive timeout if flow absent
#define P10_BL_IMU_POLL_TICKS           (2U)    // 100 Hz BNO055 poll interval (10ms)
#define P10_BL_FLOW_POLL_TICKS          (4U)    // 50 Hz PMW3901 poll interval (20ms)
#define P10_BL_MAX_AIM_DEG              (90)    // Clamp initial Pad 8 aim turn
#define P10_BL_TEL_PERIOD_TICKS         (100U)  // 500ms #TEL broadcast during BL mode

// Course Timer & Pad Display Limits
#define P10_MAX_PAD_NUM                 (8U)    // Course pads 1..8 (0 clears)
#define P10_MAX_COURSE_SECS             (999U)  // 3-digit seconds counter limit
#define P10_CMD_SUMMARY_LEN             (5U)    // 5-char command summary (no PIN)
#define P10_BACKLIGHT_LOW_TICKS         (200U)  // Refresh threshold (1.0s remaining)
#define P10_ASCII_TEN                   (10U)
#define P10_ASCII_HUNDRED               (100U)
#define P10_ASCII_DIGIT_MAX             (9U)

//------------------------------------------------------------------------------
// Autonomous Black-Line Engine API (Implemented in motors.c)
//------------------------------------------------------------------------------
void P10_BL_Init(void);
void P10_BL_Start(int aim_turn_deg, unsigned char line_turn_dir, unsigned char blank_cm);
void P10_BL_Request_Exit(unsigned char exit_dir_override);
void P10_BL_Abort(void);
void P10_BL_Tick(unsigned int elapsed_ticks);
unsigned char P10_BL_Is_Active(void);
unsigned char P10_BL_Get_Stage(void);
unsigned char P10_BL_Get_Lap_Count(void);
const char *P10_BL_Get_Stage_Label(void);
unsigned char P10_BL_Accessed_I2C(void);

//------------------------------------------------------------------------------
// Project 10 Demo State Callbacks (Implemented in serial.c)
//------------------------------------------------------------------------------
void P10_Notify_IR_Calibrated(void);
void P10_Notify_BL_Complete(void);

#endif /* PROJECT10_H_ */
