//==============================================================================
// File Name: macros.h
// Description: Central project definitions, timing constants, state machine
//              enumerations, calibration parameters, ADC thresholds, DAC
//              settings, battery-compensated kinematic time math constants,
//              and hardware port register initializations for Project 8.
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#ifndef MACROS_H_
#define MACROS_H_

#include "Include/ports.h"

//------------------------------------------------------------------------------
// General Logic & System Definitions
//------------------------------------------------------------------------------
#define ALWAYS                 (1)
#define RESET_STATE            (0)
#define TRUE                   (0x01)
#define FALSE                  (0x00)
#define NO_MOVE                (0)
#define MCLK_FREQ_MHZ          (8)
#define CLEAR_REGISTER         (0x0000)

#define OFF                    (0)
#define ON                     (1)

//------------------------------------------------------------------------------
// Display Buffer & Formatting Constants
//------------------------------------------------------------------------------
#define BLANK_SPACE            (' ')
#define DECIMAL_POINT          ('.')
#define NULL_CHAR              ('\0')
#define MAX_CHARS              (11)   // 10 visible LCD characters + null terminator
#define LAST_CHAR_INDEX        (10)
#define DISPLAY_LINES          (4)
#define LINE_1                 (0)
#define LINE_2                 (1)
#define LINE_3                 (2)
#define LINE_4                 (3)
#define FIRST_CHAR             (0U)

// LCD Character Column Positions (0 through 9)
#define COL_0                  (0U)
#define COL_1                  (1U)
#define COL_2                  (2U)
#define COL_3                  (3U)
#define COL_4                  (4U)
#define COL_5                  (5U)
#define COL_6                  (6U)
#define COL_7                  (7U)
#define COL_8                  (8U)
#define COL_9                  (9U)

// Display Column Aliases for Two-Value Telemetry (e.g. LxxxxRyyyy)
#define POS_L_LABEL            (0U)
#define POS_L_THOU             (1U)
#define POS_L_HUND             (2U)
#define POS_L_TENS             (3U)
#define POS_L_ONES             (4U)
#define POS_R_LABEL            (5U)
#define POS_R_THOU             (6U)
#define POS_R_HUND             (7U)
#define POS_R_TENS             (8U)
#define POS_R_ONES             (9U)

//------------------------------------------------------------------------------
// Compile-Time Assertions & Static Verification
//------------------------------------------------------------------------------
#ifndef STATIC_ASSERT
#define STATIC_ASSERT_GLUE(a, b) a##b
#define STATIC_ASSERT_JOIN(a, b) STATIC_ASSERT_GLUE(a, b)
#define STATIC_ASSERT(cond, name) typedef char STATIC_ASSERT_JOIN(static_assert_, name)[(cond) ? 1 : -1]
#endif

// Compile-time checks for architecture assumptions and buffer sizes
STATIC_ASSERT(sizeof(char) == 1, char_size_is_1_byte);
#if defined(__MSP430__) || defined(__MSP430FR2355__)
STATIC_ASSERT(sizeof(int) == 2, int_size_is_2_bytes);
#endif
STATIC_ASSERT(sizeof(long) == 4, long_size_is_4_bytes);
STATIC_ASSERT(MAX_CHARS == 11, lcd_buffer_length_is_11);
STATIC_ASSERT(DISPLAY_LINES == 4, lcd_lines_count_is_4);

// Division-free 5ms ticks to tenths-of-second converter via MPY32 (1/20 ~= 3277 / 65536)
#define TICKS_5MS_TO_TENTHS(ticks) ((unsigned int)(((unsigned long)(ticks) * 3277UL) >> 16))

//------------------------------------------------------------------------------
// Timer B0 Timing Parameters
// Clock: SMCLK (8 MHz) / 2 [ID__2] / 8 [TBIDEX__8] = 500 kHz (2 us per count)
//------------------------------------------------------------------------------
#define TB0CCR0_INTERVAL       (2500)  // 5 ms base system tick
STATIC_ASSERT(TB0CCR0_INTERVAL == 2500, tb0_tick_interval_is_5ms);
#define TB0CCR1_INTERVAL       (25000) // 50 ms SW1 debounce tick
#define TB0CCR2_INTERVAL       (25000) // 50 ms SW2 debounce tick

#define ADC_SAMPLE_TICKS       (2)     // 2 * 5ms = 10ms between 4-channel ADC sweeps
#define DISPLAY_TICKS_200MS    (40)    // 40 * 5ms = 200ms display & 0.2s clock update
#define BLINK_RATE_TICKS       (40)
#define DISPLAY_RATE_TICKS     (40)
#define TICKS_PER_SECOND       (200)   // 200 * 5ms = 1.000 second
#define TICKS_PER_TENTH_SEC    (20)    // 20 * 5ms = 0.100 second
#define GREENLEDBLINKRATE      (100)   // 100 * 5ms = 500ms heartbeat toggle

// Hardware Switch Debounce Parameters (50 ms per CCR1/CCR2 tick)
#define DEBOUNCE_THRESHOLD     (2)     // 2 * 50ms = 100ms debounce window
#define DEBOUNCE_TICKS         (4)
#define TIME_SEQUENCE_LIMIT    (250)
#define ONE_TIME_VAL           (1)
#define TB0IV_TBIFG_MAX        (14)

// Standard Time Intervals (in 5ms TB0CCR0 ticks)
#define TIME_0_5_SEC           (100)   // 0.5 seconds
#define TIME_1_SEC             (200)   // 1.0 second
#define TIME_2_SEC             (400)   // 2.0 seconds
#define TIME_2_5_SEC           (500)   // 2.5 seconds universal start delay
#define TIME_3_SEC             (600)   // 3.0 seconds
#define TIME_3_5_SEC           (700)   // 3.5 seconds
#define TIME_4_SEC             (800)   // 4.0 seconds
#define TIME_5_SEC             (1000)  // 5.0 seconds

// 0.2-Second Display Clock Constants
#define TIMER_STEP_0_2_SEC     (2)     // +0.2 seconds per 200ms display refresh
#define MAX_TIMER_TENTHS       (9998)  // 999.8 seconds maximum display value

#define STOPTIMER              (0)
#define TIMERSTART             (0)
#define STARTCOUNT             (0)
#define TIMECHANGEINIT         (1)

// Switch Display Strings
#define SWITCH_1_DISPLAY       ("Switch 1  ")
#define SWITCH_2_DISPLAY       ("Switch 2  ")
#define INITIAL_L4_DISPLAY     ("SW1:START ")

//------------------------------------------------------------------------------
// DAC Power Board Configuration (SAC3 Buffer Mode)
// Higher DAC count = Lower motor voltage (controls overall vehicle speed!)
//   1200 -> ~6.2V (Fast speed limit)
//   1800 -> ~4.9V (Medium cruise)
//   2100 -> ~4.4V (Controlled approach)
//   2400 -> ~3.6V (Slow creep / approach)
//   2725 -> ~2.0V (Minimum rail voltage for startup & low-current arrest)
//------------------------------------------------------------------------------
#define DAC_INIT_VALUE         (2725)  // Startup DAC count (~2.0V per Carlson lecture)
#define DAC_TARGET_6V          (1200)  // Fast calibration limit (~6.2V)
#define DAC_CRUISE_VALUE       (1800)  // Medium cruise DAC target (~4.9V)
#define DAC_CREEP_VALUE        (2400)  // Slow creep DAC target (~3.6V)
#define DAC_BRAKE_VALUE        (2725)  // Lowest motor rail voltage during stop / arrest
#define DAC_RAMP_STEP          (100)   // Step down per Timer B0 overflow (~131ms)
#define DAC_ENABLE_OVERFLOWS   (3)     // Enable LT1935 after 3 timer overflows

// Minimum battery voltage (5.00V = 500 hundredths) required before enabling
// LT1935 DAC board or auto-enabling IR emitter, preventing eZ-FET USB brownout.
#define BAT_MIN_ENABLE_HUNDREDTHS (500)

//------------------------------------------------------------------------------
// Closed-Loop IMU PID & Showcase Mode Parameters
//------------------------------------------------------------------------------
#define PID_OUT_MAX            (400)
#define PID_OUT_MIN            (-400)
#define PID_INTEGRAL_MAX       (500)

#define TURNTABLE_90_DEG       (90)
#define TURNTABLE_180_DEG      (180)
#define TURNTABLE_360_DEG      (360)
#define TURNTABLE_MAX_PWM      (1000)
#define TURNTABLE_DECEL_DEG    (25)    // Angle delta to decelerate DAC rail
#define TURNTABLE_TOLERANCE_DEG (2)
#define TURNTABLE_SETTLE_TICKS (40)    // 200ms in-window settle before concluding turn

// Mode 3: Minimum Speed / Stiction Calibration
#define MIN_SPD_START_DAC      (2500)  // Starting DAC count (~3.0V, stationary)
#define MIN_SPD_RAMP_STEP      (25)    // DAC count step per interval (~0.08V)
#define MIN_SPD_SAMPLE_TICKS   (50)    // 50 * 5ms = 250ms per voltage step
#define MIN_SPD_PULSE_TICKS    (200)   // 200 * 5ms = 1.0s verification pulse
#define MIN_SPD_MOTION_DEG     (2)     // IMU heading delta threshold to detect movement
#define MIN_SPD_MOTION_DPS     (4)     // IMU yaw rate threshold to detect movement
#define MIN_SPD_SETTLE_TICKS   (100)   // 500ms initial settle before sensing yaw

#define FIG8_CW_CIRCLE         (0)
#define FIG8_CROSSOVER         (1)
#define FIG8_CCW_CIRCLE        (2)
#define FIG8_COMPLETE          (3)
#define FIG8_CROSSOVER_TICKS   (100)   // 100 * 5ms = 0.5s straight crossover chord
#define FIG8_INNER_PULSE_ON    (4)     // 20ms on
#define FIG8_INNER_PULSE_PER   (12)    // 60ms period: 33% duty pacing for smooth sweeping circle
#define FIG8_DEADBAND_DEG      (10)

// Mode 6: Precision Agility & Stunt Showcase Parameters
#define SHOWCASE_STAGE_DELAY   (0)
#define SHOWCASE_STAGE_SPRINT  (1)
#define SHOWCASE_STAGE_SNAP180 (2)
#define SHOWCASE_STAGE_RETURN  (3)
#define SHOWCASE_STAGE_SLALOM1 (4)
#define SHOWCASE_STAGE_SLALOM2 (5)
#define SHOWCASE_STAGE_SPIN360 (6)
#define SHOWCASE_STAGE_DONE    (7)

// Inscribed Polygon Navigation Parameters (Mode 1)
#define INSCRIBED_SHAPE_TRIANGLE (0)
#define INSCRIBED_SHAPE_SQUARE   (1)
#define INSCRIBED_SHAPE_HEXAGON  (2)
#define INSCRIBED_SHAPE_OCTAGON  (3)
#define INSCRIBED_SHAPE_MAX_IDX  (3)

#define TRIANGLE_VERTICES      (3)
#define SQUARE_VERTICES        (4)
#define HEXAGON_VERTICES       (6)
#define OCTAGON_VERTICES       (8)

#define TRIANGLE_ENTRY_DEG     (60)
#define SQUARE_ENTRY_DEG       (45)
#define HEXAGON_ENTRY_DEG      (30)
#define OCTAGON_ENTRY_DEG      (22)

#define TRIANGLE_VERTEX_DEG    (120)
#define SQUARE_VERTEX_DEG      (90)
#define HEXAGON_VERTEX_DEG     (60)
#define OCTAGON_VERTEX_DEG     (45)

#define POLY_BLANKING_TICKS    (160)   // 160 * 5ms = 800ms IR blanking to clear black line
#define POLY_TURN_TOLERANCE_DEG (3)
#define POLY_MAX_CHORD_TICKS   (800)   // 4.0s safe chord timeout fallback

//------------------------------------------------------------------------------
// Clock Trimming Constants (clocks.c)
//------------------------------------------------------------------------------
#define FLL_FLLN_8MHZ          (243)
#define DCO_TAP_DEFAULT        (0x0100)
#define DCO_FREQ_TRIM_DEFAULT  (3)
#define FLL_LOOP_DELAY         (3)
#define FLL_SETTLE_CYCLES      (3000)
#define DCO_TAP_MIDPOINT       (256)
#define DCO_TAP_MASK           (0x01FF)
#define DCO_TRIM_MASK          (0x0070)
#define DCO_TRIM_SHIFT         (4)
#define DCO_MAX_DELTA_INIT     (0xFFFF)

//------------------------------------------------------------------------------
// Project Event Identifiers
//------------------------------------------------------------------------------
#define NONE                   ('N')
#define PROJECT7_RUN           ('7')
#define PROJECT8_RUN           ('8')

#define WAIT                   ('W')
#define START                  ('S')
#define RUN                    ('R')
#define END                    ('E')

//------------------------------------------------------------------------------
// Motor PWM Configuration (Timer B3 - 8 kHz PWM)
// CRITICAL RULE: PWM is NEVER used for speed control!
// Speed is governed by the analog motor supply voltage (DAC / 2x 18650 rail).
// PWM is strictly 100% (PWM_FULL) minus a small straight-line steering trim
// on the faster motor so the two cheap DC gearmotors match RPM.
//------------------------------------------------------------------------------
#define PWM_PERIOD             (1000)  // 8 MHz / 1000 = 8 kHz PWM frequency
#define PWM_ONE_OFFSET         (1)
#define PWM_FULL               (1000)  // 100% duty cycle (Full DC rail voltage)

// LCD Backlight PWM Dimming (Timer B3.1 on P6.0, 8 kHz PWM)
// Conserves battery power by lighting at 25% brightness for 5.0s on events,
// then automatically powering off when idle.
#define LCD_BACKLITE_FULL      (PWM_PERIOD)       // 1000 counts (100% full brightness)
#define LCD_BACKLITE_DIM       (250)              // 250 counts (25% quarter brightness)
#define LCD_BACKLITE_OFF       (0)                // 0 counts (Backlight completely OFF)
#define LCD_BACKLITE_TIMEOUT_TICKS (1000)         // 5.0s auto-off (1000 * 5ms)

// Straight-Line Steering Trim (ONLY place PWM differs from 100% or OFF):
// Calibrated from empirical multi-speed tests: Low R39, Med R49, High R53
#define LEFT_STRAIGHT_TRIM     (25)
#define RIGHT_STRAIGHT_TRIM    (49)

// Matched Full-Drive Duty Cycles for Left and Right Motors
#define PWM_DRIVE_LEFT         (PWM_FULL - LEFT_STRAIGHT_TRIM)
#define PWM_DRIVE_RIGHT        (PWM_FULL - RIGHT_STRAIGHT_TRIM)

// Motor H-Bridge Direction Tracking Identifiers (for hardware dead-time guard)
#define MOTOR_DIR_OFF          (0)
#define MOTOR_DIR_FWD          (1)
#define MOTOR_DIR_REV          (2)

//------------------------------------------------------------------------------
// Project 7 State Machine States (Black Line Circle Navigation)
//------------------------------------------------------------------------------
#define P7_IDLE                (0)
#define P7_WAITING_START       (1)    // 1.0s startup delay ("Waiting")
#define P7_INTERCEPTING        (2)    // Driving forward from center ("Intercept")
#define P7_BRAKE_PULSE         (3)    // Smart coast dead-time + conditional check
#define P7_WAIT_AT_LINE        (4)    // Pause on intercepted line ("Waiting")
#define P7_TURNING_INIT        (5)    // Initial turn toward circle tangent ("Turning")
#define P7_STEP_OUTER_WHEEL    (6)    // Outer-wheel pivot step ("Turning")
#define P7_STEP_INNER_WHEEL    (7)    // Inner-wheel pivot step ("Turning")
#define P7_CIRCLING            (8)    // Following black line for 2 laps ("Circling")
#define P7_TURN_INTO_CENTER    (9)    // 90-deg turn into circle center ("Turning")
#define P7_DRIVE_INTO_CENTER   (10)   // Drive forward to center of circle ("Turning")
#define P7_STOPPED             (11)   // Halted in circle center ("Stopped")
#define P7_OFFLINE_DEADTIME    (12)   // FET dead-time before center exit turn
#define P7_EXIT_DRIVE_DEADTIME (13)   // FET dead-time between center turn & drive

// Project 7 Speeds & Timing
#define P7_INTERCEPT_SPEED_L   (PWM_DRIVE_LEFT)
#define P7_INTERCEPT_SPEED_R   (PWM_DRIVE_RIGHT)
#define P7_INTERCEPT_BLIND_TICKS (25) // 100ms startup settling before line check
#define P7_INTERCEPT_DECEL_TICKS (240) // 325ms nominal fast phase before DAC creep
#define P7_DEADTIME_TICKS      (5)    // 25ms mandatory all-FETs-OFF dead-time
#define P7_SMART_BRAKE_TICKS   (4)    // 20ms max low-voltage check if coasted past line
#define P7_BRAKE_SPEED_L       (PWM_DRIVE_LEFT)
#define P7_BRAKE_SPEED_R       (PWM_DRIVE_RIGHT)
#define P7_LINE_PAUSE_TICKS    (300)  // 1.5s pause on line before turning

#define P7_TURN_SPIN_SPEED_L   (PWM_DRIVE_LEFT)
#define P7_TURN_SPIN_SPEED_R   (PWM_DRIVE_RIGHT)
#define P7_TURN_INIT_MIN_TICKS (35)   // 175ms minimum initial turn before sensor lock
#define P7_TURN_INIT_MAX_TICKS (400)  // 1.1s nominal maximum initial turn timeout
#define P7_STEP_SPEED_L        (PWM_DRIVE_LEFT)
#define P7_STEP_SPEED_R        (PWM_DRIVE_RIGHT)
#define P7_STEP_MIN_TICKS      (5)    // 25ms minimum per wheel step
#define P7_STEP_TIMEOUT_TICKS  (150)  // 750ms max per wheel step
#define P7_MAX_WALK_CYCLES     (4)    // Max alternating-wheel alignment steps

#define P7_FOLLOW_BASE_L       (PWM_DRIVE_LEFT)
#define P7_FOLLOW_BASE_R       (PWM_DRIVE_RIGHT)
#define P7_FOLLOW_FAST_L       (PWM_DRIVE_LEFT)
#define P7_FOLLOW_FAST_R       (PWM_DRIVE_RIGHT)
#define P7_FOLLOW_PIVOT_OFF    (WHEEL_OFF)
#define P7_RECOVERY_FWD_L      (PWM_DRIVE_LEFT)
#define P7_RECOVERY_FWD_R      (PWM_DRIVE_RIGHT)
#define P7_RECOVERY_REV_L      (PWM_DRIVE_LEFT)
#define P7_RECOVERY_REV_R      (PWM_DRIVE_RIGHT)
#define P7_GENTLE_MOD_MASK     (0x01) // Alternate straight/pivot every 5ms tick on gray

// Two-Lap Circle Progress Integration Math
#define PROGRESS_WEIGHT_STRAIGHT (4)
#define PROGRESS_WEIGHT_PIVOT    (2)
#define PROGRESS_WEIGHT_STOPPED  (0)

#define P7_SINGLE_LAP_TICKS    (2080) // ~14.0s nominal full-speed equivalent per lap
#define P7_TWO_LAPS_TICKS      (4160) // ~28.0s nominal full-speed equivalent for 2 laps
#define P7_SINGLE_LAP_UNITS    (5973UL) // 2800 * 4 kinematic progress units per lap
#define P7_TWO_LAPS_UNITS      (11947UL) // 5600 * 4 kinematic progress units for 2 laps
#define P7_MAX_ALIGN_CREDIT_TICKS (200)  // Max equivalent lap ticks credited from alignment

// Exit Into Circle Center Timing
#define P7_EXIT_TURN_SPEED_L   (PWM_DRIVE_LEFT)
#define P7_EXIT_TURN_SPEED_R   (PWM_DRIVE_RIGHT)
#define P7_EXIT_TURN_TICKS     (150)   // 375ms nominal 90-degree inward turn
#define P7_EXIT_DRIVE_SPEED_L  (PWM_DRIVE_LEFT)
#define P7_EXIT_DRIVE_SPEED_R  (PWM_DRIVE_RIGHT)
#define P7_EXIT_DRIVE_TICKS    (180)  // 900ms nominal forward travel to circle center
#define P7_EXIT_DRIVE_MIN_TICKS (120) // 600ms minimum center exit drive clamp
#define P7_EXIT_DRIVE_MAX_TICKS (260) // 1.30s maximum center exit drive clamp

//------------------------------------------------------------------------------
// 2x 18650 Li-Ion Battery Voltage Compensation Math Constants
//   2x 18650 Full Charge = 8.40V (840 hundredths)
//   2x 18650 Nominal     = 7.60V (760 hundredths)
//   2x 18650 Depleted    = 6.40V (640 hundredths)
//   DC Motor Deadzone    = 1.20V (120 hundredths stiction/brush drop)
//------------------------------------------------------------------------------
#define P7_REF_BAT_HUNDREDTHS      (760)
#define P7_MOTOR_DEADZONE_HUNDREDTHS (120)
#define P7_REF_NET_VOLT            (P7_REF_BAT_HUNDREDTHS - P7_MOTOR_DEADZONE_HUNDREDTHS)
#define P7_BAT_CLAMP_MIN           (640)
#define P7_BAT_CLAMP_MAX           (840)
#define BAT_EMA_WEIGHT_OLD         (3)
#define BAT_EMA_SHIFT              (2)

// Circle Travel Directions
#define DIR_CW                 (1)    // Clockwise (Center is to the Right)
#define DIR_CCW                (2)    // Counter-Clockwise (Center is to the Left)

//------------------------------------------------------------------------------
// ADC, Calibration & Line Sensor Definitions
//------------------------------------------------------------------------------
#define ADC_CHANNEL_THUMB      (0)    // Sequence Step 0: Channel A5 (Thumbwheel)
#define ADC_CHANNEL_LEFT       (1)    // Sequence Step 1: Channel A2 (Left Detector)
#define ADC_CHANNEL_RIGHT      (2)    // Sequence Step 2: Channel A3 (Right Detector)
#define ADC_CHANNEL_BAT        (3)    // Sequence Step 3: Channel A8 (Battery Monitor)
#define ADC_SHIFT_12_TO_10     (2)    // Right-shift by 2 (divide 12-bit by 4 -> 0..1023)

// Battery Divider Scaling: V_bat = ADC_Bat * 9.90V / 1023 -> 990 hundredths
#define BAT_MULT_HUNDREDTHS    (990UL)
#define ADC_MAX_10BIT          (1023UL)

// IR Emitter States
#define EMITTER_OFF            (0)
#define EMITTER_ON             (1)

// Calibration Wizard Steps (cycled via SW2 when idle)
#define CAL_STEP_LIVE          (0)
#define CAL_STEP_AMBIENT       (1)
#define CAL_STEP_WHITE         (2)
#define CAL_STEP_BLACK         (3)
#define CAL_STEP_SUMMARY       (4)

// Thumbwheel Display Inspection Ranges (0..1023)
#define THUMB_PAGE_1_MAX       (340)  // 0..340: Live L/R detectors & Battery Voltage
#define THUMB_PAGE_2_MAX       (680)  // 341..680: Calibrated Ambient & White values
                                      // 681..1023: Calibrated Black & Thresholds

// Default / Fallback Calibration Values (10-bit scale: 0 to 1023)
#define DEFAULT_AMBIENT_L      (40)
#define DEFAULT_AMBIENT_R      (40)
#define DEFAULT_WHITE_L        (600)   // Default white calibrated between 580 and 630
#define DEFAULT_WHITE_R        (600)
#define DEFAULT_BLACK_L        (980)
#define DEFAULT_BLACK_R        (980)

#define BLACK_LINE_THRESHOLD_L (910)   // Default black line threshold requested = 910
#define BLACK_LINE_THRESHOLD_R (910)
#define GRAY_LINE_THRESHOLD_L  (755)   // Midpoint between 600 (white) and 910 (black)
#define GRAY_LINE_THRESHOLD_R  (755)
#define BLACK_LINE_THRESHOLD   (910)
#define MIN_CAL_SPAN           (40)

// Bit-Shift Constants for Division-Free Threshold & Time Math
#define SHIFT_DIV_2            (1)
#define SHIFT_DIV_4            (2)
#define SHIFT_DIV_8            (3)

// Surface Position Classifications
#define LINE_NONE              (0)
#define LINE_LEFT              (1)
#define LINE_RIGHT             (2)
#define LINE_CENTER            (3)
#define LINE_GRAY_LEFT         (4)
#define LINE_GRAY_RIGHT        (5)

// Detector Side Identifiers
#define DETECTOR_NONE          (0)
#define DETECTOR_LEFT          (1)
#define DETECTOR_RIGHT         (2)

// Binary-Coded Decimal (BCD) Conversion Weights
#define BCD_THOUSANDS_WEIGHT   (1000)
#define BCD_HUNDREDS_WEIGHT    (100)
#define BCD_TENS_WEIGHT        (10)
#define BCD_ONES_WEIGHT        (1)
#define ASCII_CHAR_OFFSET      (0x30)

//------------------------------------------------------------------------------
// Default Hardware Port Register Initializations
//------------------------------------------------------------------------------
#define PxOUT_INIT_LOW         (0x00)
#define PxDIR_INPUT_ALL        (0x00)
#define PxREN_DISABLE_ALL      (0x00)
#define PxSEL_GPIO_ALL         (0x00)
#define PxIFG_CLEAR_ALL        (0x00)

// Port 1 Initialization Values
#define P1OUT_INIT             (PxOUT_INIT_LOW)
#define P1DIR_INIT             (RED_LED | UCA0TXD)
#define P1SEL0_INIT            (UCA0RXD | UCA0TXD)
#define P1SEL1_INIT            (PxSEL_GPIO_ALL)
#define P1SELC_ANALOG_PINS     (A1_SEEED | V_DETECT_L | V_DETECT_R | A4_SEEED | V_THUMB)
#define P1REN_INIT             (PxREN_DISABLE_ALL)

// Port 2 Initialization Values
// P2.0 (SLOW_CLK) is initialized as input with pull-up for BNO055 SDA
#define P2OUT_INIT             (SW2 | CHECK_BAT | SLOW_CLK)
#define P2DIR_INIT             (CHECK_BAT | IR_LED | IOT_RUN_CPU | DAC_ENB | LFXOUT)
#define P2SEL0_INIT            (PxSEL_GPIO_ALL)
#define P2SEL1_INIT            (LFXOUT | LFXIN)
#define P2REN_INIT             (SW2 | SLOW_CLK)
#define P2IES_INIT             (SW2)
#define P2IFG_INIT             (PxIFG_CLEAR_ALL)
#define P2IE_INIT              (SW2)

// Port 3 Initialization Values
// P3.4 (SMCLK) is initialized as input with pull-up for BNO055 SCL
#define P3OUT_INIT             (SMCLK)
#define P3DIR_INIT             (TEST_PROBE | OA2O | DAC_CNTL1 | IOT_LINK_CPU | IOT_EN_CPU)
#define P3SEL0_INIT            (PxSEL_GPIO_ALL)
#define P3SEL1_INIT            (PxSEL_GPIO_ALL)
#define P3SELC_ANALOG_PINS     (OA2O | OA2N | OA2P | DAC_CNTL)
#define P3REN_INIT             (SMCLK)

// Port 4 Initialization Values
#define P4OUT_INIT             (RESET_LCD | SW1 | UCB1_CS_LCD)
#define P4DIR_INIT             (RESET_LCD | UCA1TXD | UCB1_CS_LCD | UCB1CLK | UCB1SIMO)
#define P4SEL0_INIT            (UCA1RXD | UCA1TXD | UCB1CLK | UCB1SIMO | UCB1SOMI)
#define P4SEL1_INIT            (PxSEL_GPIO_ALL)
#define P4REN_INIT             (SW1)
#define P4IES_INIT             (SW1)
#define P4IFG_INIT             (PxIFG_CLEAR_ALL)
#define P4IE_INIT              (SW1)

// Port 5 Initialization Values
#define P5OUT_INIT             (IOT_BOOT_CPU)
#define P5DIR_INIT             (IOT_BOOT_CPU)
#define P5SEL0_INIT            (PxSEL_GPIO_ALL)
#define P5SEL1_INIT            (PxSEL_GPIO_ALL)
#define P5SELC_ANALOG_PINS     (V_BAT | V_5_0 | V_DAC | V_3_3)
#define P5REN_INIT             (PxREN_DISABLE_ALL)

// Port 6 Initialization Values
#define P6OUT_INIT             (LCD_BACKLITE)
#define P6DIR_INIT             (L_FORWARD | R_FORWARD | L_REVERSE | R_REVERSE | LCD_BACKLITE | P6_5 | GRN_LED)
#define P6SEL0_INIT            (R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE)
#define P6SEL1_INIT            (PxSEL_GPIO_ALL)
#define P6REN_INIT             (PxREN_DISABLE_ALL)

#endif /* MACROS_H_ */
