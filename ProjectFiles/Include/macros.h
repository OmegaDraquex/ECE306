//==============================================================================
// File Name: macros.h
// Description: Central project definitions, timing constants, state machine
//              enumerations, calibration parameters, ADC thresholds, DAC
//              settings, battery-compensated kinematic time math constants,
//              and hardware port register initializations.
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
#define FIRST_CHAR             (0)

// LCD Character Column Positions (0 through 9)
#define COL_0                  (0)
#define COL_1                  (1)
#define COL_2                  (2)
#define COL_3                  (3)
#define COL_4                  (4)
#define COL_5                  (5)
#define COL_6                  (6)
#define COL_7                  (7)
#define COL_8                  (8)
#define COL_9                  (9)

// Legacy Display Column Aliases (Used in Display.c)
#define POS_L_LABEL            (0)
#define POS_L_THOU             (1)
#define POS_L_HUND             (2)
#define POS_L_TENS             (3)
#define POS_L_ONES             (4)
#define POS_R_LABEL            (5)
#define POS_R_THOU             (6)
#define POS_R_HUND             (7)
#define POS_R_TENS             (8)
#define POS_R_ONES             (9)

//------------------------------------------------------------------------------
// Timer B0 Timing Parameters
// Clock: SMCLK (8 MHz) / 2 [ID__2] / 8 [TBIDEX__8] = 500 kHz (2 us per count)
//------------------------------------------------------------------------------
#define TB0CCR0_INTERVAL       (2500)  // 5 ms base system tick
#define TB0CCR1_INTERVAL       (25000) // 50 ms SW1 debounce tick
#define TB0CCR2_INTERVAL       (25000) // 50 ms SW2 debounce tick

#define ADC_SAMPLE_TICKS       (2)     // 2 * 5ms = 10ms between 4-channel ADC sweeps
#define DISPLAY_TICKS_200MS    (40)    // 40 * 5ms = 200ms display & 0.2s clock update
#define BLINK_RATE_TICKS       (40)
#define DISPLAY_RATE_TICKS     (40)
#define TICKS_PER_SECOND       (200)   // 200 * 5ms = 1.000 second
#define TICKS_PER_TENTH_SEC    (20)    // 20 * 5ms = 0.100 second
#define GREENLEDBLINKRATE      (100)   // 100 * 5ms = 500ms heartbeat toggle

// HW6 Interrupt Debounce Parameters (50 ms per CCR1/CCR2 tick)
#define DEBOUNCE_THRESHOLD     (16)    // 16 * 50ms = 800ms debounce window
#define DEBOUNCE_TICKS         (4)
#define TIME_SEQUENCE_LIMIT    (250)
#define ONE_TIME_VAL           (1)
#define TB0IV_TBIFG_MAX        (14)

// Standard Time Intervals (in 5ms TB0CCR0 ticks)
#define TIME_0_5_SEC           (100)   // 0.5 seconds
#define TIME_1_SEC             (200)   // 1.0 second
#define TIME_2_SEC             (400)   // 2.0 seconds
#define TIME_3_SEC             (600)   // 3.0 seconds
#define TIME_3_5_SEC           (700)   // 3.5 seconds
#define TIME_4_SEC             (800)   // 4.0 seconds
#define TIME_5_SEC             (1000)  // 5.0 seconds

// Project 7 0.2-Second Display Clock Constants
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
//   1200 -> ~6.2V (Fast)
//   1800 -> ~4.9V (Medium cruise)
//   2100 -> ~4.4V (Controlled cruise)
//   2400 -> ~3.6V (Pre-intercept creep / gentle approach)
//   2725 -> ~2.0V (Minimum rail voltage for startup & low-current arrest)
//------------------------------------------------------------------------------
#define DAC_INIT_VALUE         (2725)  // Startup DAC count (~2.0V per Carlson lecture)
#define DAC_TARGET_6V          (1800)  // Steady analog voltage for controlled cruise
#define DAC_CRUISE_VALUE       (1600)  // Normal line-following & intercept DAC target
#define DAC_CREEP_VALUE        (1800)  // Reduced voltage when approaching line / turning
#define DAC_BRAKE_VALUE        (2725)  // Lowest motor rail voltage during stop / arrest
#define DAC_RAMP_STEP          (100)   // Step down per Timer B0 overflow (~131ms)
#define DAC_ENABLE_OVERFLOWS   (3)     // Enable LT1935 after 3 timer overflows

// Minimum battery voltage (5.00V = 500 hundredths) required before enabling
// LT1935 DAC board or auto-enabling IR emitter, preventing eZ-FET USB brownout
// during CCS flashing when the battery switch is OFF.
#define BAT_MIN_ENABLE_HUNDREDTHS (500)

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
#define PROJECT5_RUN           ('5')
#define PROJECT6_RUN           ('6')
#define PROJECT7_RUN           ('7')

// Legacy Movement Identifiers
#define STRAIGHT               ('L')
#define CIRCLE                 ('C')
#define FIGURE8                ('F')
#define TRIANGLE               ('T')
#define STRAIGHT_TEST          ('A')
#define WHEEL_TEST             ('P')
#define WAIT                   ('W')
#define START                  ('S')
#define RUN                    ('R')
#define END                    ('E')
#define WAITING2START          (50)
#define WHEEL_COUNT_TIME       (10)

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

// Straight-Line Steering Trim (ONLY place PWM differs from 100% or OFF):
#define LEFT_STRAIGHT_TRIM     (0)
#define RIGHT_STRAIGHT_TRIM    (10)

// Matched Full-Drive Duty Cycles for Left and Right Motors
#define PWM_DRIVE_LEFT         (PWM_FULL - LEFT_STRAIGHT_TRIM)
#define PWM_DRIVE_RIGHT        (PWM_FULL - RIGHT_STRAIGHT_TRIM)

// Motor H-Bridge Direction Tracking Identifiers (for hardware dead-time guard)
#define MOTOR_DIR_OFF          (0)
#define MOTOR_DIR_FWD          (1)
#define MOTOR_DIR_REV          (2)

// Project 5 Speed Settings (Full matched PWM; no PWM speed throttling)
#define FWD_SPEED_LEFT         (PWM_DRIVE_LEFT)
#define FWD_SPEED_RIGHT        (PWM_DRIVE_RIGHT)
#define REV_SPEED_LEFT         (PWM_DRIVE_LEFT)
#define REV_SPEED_RIGHT        (PWM_DRIVE_RIGHT)
#define SPIN_SPEED_LEFT        (PWM_DRIVE_LEFT)
#define SPIN_SPEED_RIGHT       (PWM_DRIVE_RIGHT)

// Legacy Project 4 Constants
#define RIGHT_PWM_STRAIGHT     (PWM_DRIVE_RIGHT)
#define LEFT_PWM_STRAIGHT      (PWM_DRIVE_LEFT)
#define TRAVEL_DISTANCE        (33)
#define RIGHT_PWM_CIRCLE       (PWM_DRIVE_RIGHT)
#define LEFT_PWM_CIRCLE        (PWM_DRIVE_LEFT)
#define CIRCLE_DISTANCE        (119)
#define RIGHT_PWM_TRIANGLE     (PWM_DRIVE_RIGHT)
#define LEFT_PWM_TRIANGLE      (PWM_DRIVE_LEFT)
#define RIGHT_PWM_TRIANGLE_TURN (WHEEL_OFF)
#define TRIANGLE_LEG           (38)
#define TRIANGLE_TURN          (52)
#define ACCEL_SPEED_START      (PWM_DRIVE_RIGHT)
#define ACCEL_SPEED_MAX        (PWM_FULL)
#define ACCEL_SPEED_STEP       (50)
#define ACCEL_STEP_TIME        (20)

//------------------------------------------------------------------------------
// Project 5 State Machine States
//------------------------------------------------------------------------------
#define P5_IDLE                (0)
#define P5_WAIT_START          (0)
#define P5_START_DELAY         (1)
#define P5_FWD_1               (2)
#define P5_PAUSE_1             (3)
#define P5_REV_2               (4)
#define P5_PAUSE_2             (5)
#define P5_FWD_2               (6)
#define P5_PAUSE_3             (7)
#define P5_SPIN_CW             (8)
#define P5_PAUSE_4             (9)
#define P5_SPIN_CCW            (10)
#define P5_PAUSE_5             (11)
#define P5_DONE                (12)

//------------------------------------------------------------------------------
// Project 6 State Machine & Alignment Parameters (Retained, Matched PWM)
//------------------------------------------------------------------------------
#define P6_IDLE                (0)
#define P6_START_DELAY         (1)
#define P6_SEARCH_LINE         (2)
#define P6_LINE_DETECTED_STOP  (3)
#define P6_STEP_OUTER_WHEEL    (4)
#define P6_STEP_INNER_WHEEL    (5)
#define P6_LINE_ALIGNED        (6)
#define P6_ALIGN_TURN_1        (4)
#define P6_LINE_WALK           (5)

#define P6_SEARCH_SPEED_LEFT   (PWM_DRIVE_LEFT)
#define P6_SEARCH_SPEED_RIGHT  (PWM_DRIVE_RIGHT)
#define P6_STEP_SPEED_LEFT     (PWM_DRIVE_LEFT)
#define P6_STEP_SPEED_RIGHT    (PWM_DRIVE_RIGHT)
#define P6_STEP_SPEED          (PWM_FULL)
#define P6_MAX_WALK_CYCLES     (6)
#define P6_STEP_MIN_TICKS      (5)
#define P6_STEP_TIMEOUT_TICKS  (120)

//------------------------------------------------------------------------------
// Project 7 State Machine States (Black Line Circle Navigation)
//------------------------------------------------------------------------------
#define P7_IDLE                (0)
#define P7_WAITING_START       (1)    // 1.0s startup delay ("Waiting")
#define P7_INTERCEPTING        (2)    // Driving forward from center ("Intercept")
#define P7_BRAKE_PULSE         (3)    // Smart coast dead-time + conditional check
#define P7_WAIT_AT_LINE        (4)    // Pause on intercepted line ("Waiting")
#define P7_TURNING_INIT        (5)    // Initial turn toward circle tangent ("Turning")
#define P7_STEP_OUTER_WHEEL    (6)    // Project 6 outer-wheel pivot step ("Turning")
#define P7_STEP_INNER_WHEEL    (7)    // Project 6 inner-wheel pivot step ("Turning")
#define P7_CIRCLING            (8)    // Following black line for 2 laps ("Circling")
#define P7_TURN_INTO_CENTER    (9)    // 90-deg turn into circle center ("Turning")
#define P7_DRIVE_INTO_CENTER   (10)   // Drive forward to center of circle ("Turning")
#define P7_STOPPED             (11)   // Halted in circle center ("Stopped")
#define P7_OFFLINE_DEADTIME    (12)   // FET dead-time before center exit turn
#define P7_EXIT_DRIVE_DEADTIME (13)   // FET dead-time between center turn & drive

//------------------------------------------------------------------------------
// Project 7 Speeds (PWM is strictly 100% minus straight-line motor trim)
//------------------------------------------------------------------------------
// 1. Intercept Phase Speeds & Timing
#define P7_INTERCEPT_SPEED_L   (PWM_DRIVE_LEFT)
#define P7_INTERCEPT_SPEED_R   (PWM_DRIVE_RIGHT)
#define P7_INTERCEPT_BLIND_TICKS (25) // 100ms startup settling before line check
#define P7_INTERCEPT_DECEL_TICKS (240) // 325ms nominal fast phase before DAC creep
#define P7_DEADTIME_TICKS      (5)    // 25ms mandatory all-FETs-OFF dead-time
#define P7_SMART_BRAKE_TICKS   (4)    // 20ms max low-voltage check if coasted past line
#define P7_BRAKE_SPEED_L       (PWM_DRIVE_LEFT)
#define P7_BRAKE_SPEED_R       (PWM_DRIVE_RIGHT)
#define P7_LINE_PAUSE_TICKS    (300)  // 1.5s pause on line before turning

// 2. Turn & Alternating-Wheel Pivot Alignment
#define P7_TURN_SPIN_SPEED_L   (PWM_DRIVE_LEFT)
#define P7_TURN_SPIN_SPEED_R   (PWM_DRIVE_RIGHT)
#define P7_TURN_INIT_MIN_TICKS (35)   // 175ms minimum initial turn before sensor lock
#define P7_TURN_INIT_MAX_TICKS (220)  // 1.1s nominal maximum initial turn timeout
#define P7_STEP_SPEED_L        (PWM_DRIVE_LEFT)
#define P7_STEP_SPEED_R        (PWM_DRIVE_RIGHT)
#define P7_STEP_MIN_TICKS      (5)    // 25ms minimum per wheel step
#define P7_STEP_TIMEOUT_TICKS  (150)  // 750ms max per wheel step
#define P7_MAX_WALK_CYCLES     (4)    // Max alternating-wheel alignment steps

// 3. Circle Line-Following (Pure Matched PWM + Time-Sliced Gentle Steering)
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

// 4. Two-Lap Circle Duration & Kinematic Progress Integration Math
//    Each 5ms tick is weighted by chassis center-of-mass forward velocity:
//      - Both wheels forward (LINE_CENTER):        4 progress units / tick (1.00 * v0)
//      - Single-wheel pivot (LINE_LEFT / RIGHT):   2 progress units / tick (0.50 * v0)
//      - Stopped / Deadtime / Spin-in-place:       0 progress units / tick (0.00 * v0)
#define PROGRESS_WEIGHT_STRAIGHT (4)
#define PROGRESS_WEIGHT_PIVOT    (2)
#define PROGRESS_WEIGHT_STOPPED  (0)

#define P7_SINGLE_LAP_TICKS    (2800) // 14.0s nominal full-speed equivalent per lap
#define P7_TWO_LAPS_TICKS      (5600) // 28.0s nominal full-speed equivalent for 2 laps
#define P7_SINGLE_LAP_UNITS    (11200UL) // 2800 * 4 kinematic progress units per lap
#define P7_TWO_LAPS_UNITS      (22400UL) // 5600 * 4 kinematic progress units for 2 laps
#define P7_MAX_ALIGN_CREDIT_TICKS (200)  // Max equivalent lap ticks credited from alignment

// 5. Exit Into Circle Center Timing (Nominal @ 7.60V 2x 18650 reference)
#define P7_EXIT_TURN_SPEED_L   (PWM_DRIVE_LEFT)
#define P7_EXIT_TURN_SPEED_R   (PWM_DRIVE_RIGHT)
#define P7_EXIT_TURN_TICKS     (75)   // 375ms nominal 90-degree inward turn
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
//   Net Effective Reference Voltage = 760 - 120 = 640 hundredths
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
// ADC, Calibration & Line Sensor Definitions (Project 6 & Project 7)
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
#define DEFAULT_WHITE_L        (780)
#define DEFAULT_WHITE_R        (760)
#define DEFAULT_BLACK_L        (980)
#define DEFAULT_BLACK_R        (980)

#define BLACK_LINE_THRESHOLD_L (890)
#define BLACK_LINE_THRESHOLD_R (890)
#define GRAY_LINE_THRESHOLD_L  (820)
#define GRAY_LINE_THRESHOLD_R  (820)
#define BLACK_LINE_THRESHOLD   (890)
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

// Port 2 Initialization Values (CHECK_BAT high enables Q2 & battery sense FETs;
// IR_LED and DAC_ENB start LOW so USB flashing is never overloaded)
#define P2OUT_INIT             (SW2 | CHECK_BAT)
#define P2DIR_INIT             (CHECK_BAT | IR_LED | IOT_RUN_CPU | DAC_ENB | LFXOUT)
#define P2SEL0_INIT            (PxSEL_GPIO_ALL)
#define P2SEL1_INIT            (LFXOUT | LFXIN)
#define P2REN_INIT             (SW2)
#define P2IES_INIT             (SW2)
#define P2IFG_INIT             (PxIFG_CLEAR_ALL)
#define P2IE_INIT              (SW2)

// Port 3 Initialization Values (IOT_EN_CPU held LOW in Project 7 so ESP32 does
// not draw boot current during USB flashing or circle runs)
#define P3OUT_INIT             (PxOUT_INIT_LOW)
#define P3DIR_INIT             (TEST_PROBE | OA2O | SMCLK | DAC_CNTL1 | IOT_EN_CPU)
#define P3SEL0_INIT            (SMCLK)
#define P3SEL1_INIT            (PxSEL_GPIO_ALL)
#define P3SELC_ANALOG_PINS     (OA2O | OA2N | OA2P | DAC_CNTL)
#define P3REN_INIT             (PxREN_DISABLE_ALL)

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
#define P5OUT_INIT             (PxOUT_INIT_LOW)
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
