//==============================================================================
// File Name:    macros.h
// Description:  Central project definitions, timing parameters, state machine
//               constants, ADC thresholds, and hardware register configurations.
//
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#ifndef MACROS_H_
#define MACROS_H_

#include "Include/ports.h"

//------------------------------------------------------------------------------
// General Logic & System Definitions
//------------------------------------------------------------------------------
#define ALWAYS                  (1)
#define RESET_STATE             (0)
#define TRUE                    (0x01)
#define FALSE                   (0x00)
#define NO_MOVE                 (0)
#define MCLK_FREQ_MHZ           (8)       // Master clock frequency = 8 MHz
#define CLEAR_REGISTER          (0x0000)

// Standard Logic States
#define OFF                     (0)
#define ON                      (1)

//------------------------------------------------------------------------------
// Display Buffer & Formatting Constants
//------------------------------------------------------------------------------
#define BLANK_SPACE             (' ')
#define MAX_CHARS               (11)      // 10 visible characters + 1 null terminator
#define LAST_CHAR_INDEX         (10)
#define DISPLAY_LINES           (4)
#define LINE_1                  (0)
#define LINE_2                  (1)
#define LINE_3                  (2)
#define LINE_4                  (3)
#define FIRST_CHAR              (0)

//------------------------------------------------------------------------------
// Timer B0 Timing Parameters (Base Interrupt Tick = 50 ms)
//------------------------------------------------------------------------------
// Clock calculation: SMCLK (8MHz) / 2 [ID__2] / 8 [TBIDEX__8] = 500 kHz
// 500,000 counts/sec / 20 Hz = 25,000 counts per 50 ms
#define TB0CCR0_INTERVAL        (25000)   // 50 ms tick for Backlight & Display
#define TB0CCR1_INTERVAL        (25000)   // 50 ms tick for SW1 Debounce Timer
#define TB0CCR2_INTERVAL        (25000)   // 50 ms tick for SW2 Debounce Timer

#define BLINK_RATE_TICKS        (4)       // 4 * 50ms = 200ms toggle (2.5 blinks/sec)
#define DISPLAY_RATE_TICKS      (4)       // 4 * 50ms = 200ms display update rate
#define DEBOUNCE_THRESHOLD      (20)      // 20 * 50ms = 1000ms debounce (800-1200ms range)
#define TIME_SEQUENCE_LIMIT     (250)     // Carlson Time_Sequence rollover limit
#define TIME_SEQUENCE_RATE      (50)      // 50 ms time base
#define ONE_TIME_VAL            (1)       // Flag value for one_time
#define TB0IV_TBIFG_MAX         (14)      // Max value for __even_in_range(TB0IV, 14)

#define DISPLAY_TICKS_200MS     (4)       // 4 * 50ms = 200ms display refresh
#define TICKS_PER_SECOND        (20)      // 20 * 50ms = 1000ms (1.0 sec)

#define TIME_1_SEC              (1 * TICKS_PER_SECOND)
#define TIME_2_SEC              (2 * TICKS_PER_SECOND)
#define TIME_3_SEC              (3 * TICKS_PER_SECOND)
#define TIME_4_SEC              (4 * TICKS_PER_SECOND)
#define TIME_5_SEC              (5 * TICKS_PER_SECOND)

#define STOPTIMER               (0)
#define TIMERSTART              (0)
#define STARTCOUNT              (0)
#define TIMECHANGEINIT          (1)
#define GREENLEDBLINKRATE       (10)      // 10 * 50ms = 500ms blink period

// Switch Display Strings (Line 4)
#define SWITCH_1_DISPLAY        ("Switch  1 ")
#define SWITCH_2_DISPLAY        ("Switch  2 ")
#define INITIAL_L4_DISPLAY      ("WAITING...")

//------------------------------------------------------------------------------
// Project Event Identifiers
//------------------------------------------------------------------------------
#define NONE                    ('N')
#define PROJECT5_RUN            ('5')
#define PROJECT6_RUN            ('6')

// Legacy Movement Identifiers
#define STRAIGHT                ('L')
#define CIRCLE                  ('C')
#define FIGURE8                 ('F')
#define TRIANGLE                ('T')
#define STRAIGHT_TEST           ('A')
#define WHEEL_TEST              ('P')
#define WAIT                    ('W')
#define START                   ('S')
#define RUN                     ('R')
#define END                     ('E')
#define WAITING2START           (50)
#define WHEEL_COUNT_TIME        (10)

//------------------------------------------------------------------------------
// Clock Trimming Constants (Eliminating Magic Numbers in clocks.c)
//------------------------------------------------------------------------------
#define FLL_FLLN_8MHZ           (243)     // 243 + 1 = 244 multiplier for 32.768kHz -> 8MHz
#define DCO_TAP_DEFAULT         (0x0100)  // Midpoint DCO tap = 256
#define DCO_FREQ_TRIM_DEFAULT   (3)
#define FLL_LOOP_DELAY          (3)
#define DCO_TAP_MIDPOINT        (256)
#define DCO_TRIM_SHIFT          (4)
#define DCO_MAX_DELTA_INIT      (0xFFFF)

//------------------------------------------------------------------------------
// Motor PWM Configuration (Timer B3)
//------------------------------------------------------------------------------
#define PWM_PERIOD              (1000)    // 8MHz / 1000 = 8kHz PWM frequency

// Project 5 Speed Settings
#define FWD_SPEED_RIGHT         (950)
#define FWD_SPEED_LEFT          (950)
#define REV_SPEED_RIGHT         (950)
#define REV_SPEED_LEFT          (950)
#define SPIN_SPEED_RIGHT        (950)
#define SPIN_SPEED_LEFT         (950)

// Project 6 Motion Speeds & Turn Calibrations
#define P6_ALIGN_SPIN_SPEED     (450)     // Controlled spin speed for alignment
#define P6_ALIGN_TURN_TIME      (70)      // ~350ms spin duration to straddle circle

// Legacy Project 4 Constants
#define RIGHT_PWM_STRAIGHT      (620)
#define LEFT_PWM_STRAIGHT       (620)
#define TRAVEL_DISTANCE         (33)
#define RIGHT_PWM_CIRCLE        (525)
#define LEFT_PWM_CIRCLE         (950)
#define CIRCLE_DISTANCE         (119)
#define RIGHT_PWM_TRIANGLE      (620)
#define LEFT_PWM_TRIANGLE       (620)
#define RIGHT_PWM_TRIANGLE_TURN (0)
#define TRIANGLE_LEG            (38)
#define TRIANGLE_TURN           (52)
#define ACCEL_SPEED_START       (550)
#define ACCEL_SPEED_MAX         (950)
#define ACCEL_SPEED_STEP        (50)
#define ACCEL_STEP_TIME         (20)

//------------------------------------------------------------------------------
// Project 5 State Machine States
//------------------------------------------------------------------------------
#define P5_IDLE                 (0)
#define P5_WAIT_START           (0)
#define P5_START_DELAY          (1)
#define P5_FWD_1                (2)
#define P5_PAUSE_1              (3)
#define P5_REV_2                (4)
#define P5_PAUSE_2              (5)
#define P5_FWD_2                (6)
#define P5_PAUSE_3              (7)
#define P5_SPIN_CW              (8)
#define P5_PAUSE_4              (9)
#define P5_SPIN_CCW             (10)
#define P5_PAUSE_5              (11)
#define P5_DONE                 (12)

//------------------------------------------------------------------------------
// Project 6 State Machine States
//------------------------------------------------------------------------------
#define P6_IDLE                 (0)
#define P6_START_DELAY          (1)       // 1-second required start delay
#define P6_SEARCH_LINE          (2)       // Driving forward toward circle
#define P6_LINE_DETECTED_STOP   (3)       // 3-to-5 second required stop
#define P6_ALIGN_TURN_1         (4)       // Turn 1: Sweep past the line
#define P6_ALIGN_TURN_2         (5)       // Turn 2: Counter-correct back onto the line
#define P6_LINE_ALIGNED         (6)       // Aligned and stopped over the line

//------------------------------------------------------------------------------
// Project 6 Motion Speeds & Turn Durations (5ms Timer B0 ticks)
//------------------------------------------------------------------------------
#define P6_SEARCH_SPEED_LEFT    (550)     // Forward search speed
#define P6_SEARCH_SPEED_RIGHT   (550)
#define P6_ALIGN_SPIN_FAST      (500)     // Primary sweep speed
#define P6_ALIGN_SPIN_SLOW      (470)     // Slow, controlled reverse lock speed
//------------------------------------------------------------------------------
// Project 6 Line-Walk Parameters
//------------------------------------------------------------------------------
#define P6_WALK_TIME_TICKS      (60)      // 60 * 5ms = 300ms line walk to square chassis

#define P6_WALK_SPEED_BASE      (490)     // Slow forward crawl along the tape
#define P6_WALK_SPEED_STEER     (530)     // Outside wheel push during line adjustment
#define P6_WALK_SPEED_SLOW      (450)     // Inside wheel crawl during line adjustment

// State name alias
#define P6_LINE_WALK            (5)       // State 5: Active line crawl

#define TIME_3_5_SEC            (700)     // 700 * 5ms = 3500ms (in the 3-5s window)
#define P6_TURN_CLEAR_TICKS     (5)      // 5ms (spin clear of initial tape)
#define P6_OVERSHOOT_TICKS      (90)      // 24ms (carry past the line)
#define P6_ALIGN_MAX_TICKS      (180)
// Turn Directions
#define SPIN_DIR_RIGHT          (1)
#define SPIN_DIR_LEFT           (2)

// Calibrated Line Thresholds (Adjust to match your current white vs black readings)
#define BLACK_LINE_THRESHOLD_L  (910)     // White ~970-985, Black ~1020
#define BLACK_LINE_THRESHOLD_R  (910)     // White ~850-900, Black ~1020
#define MAX_ALIGN_CYCLES        (3)       // Number of settle cycles (set to 2 or 3)
#define P6_PIVOT_SPEED          (650)     // Outside wheel speed to swing the arc
#define P6_PIVOT_TIME_TICKS     (50)
#define P6_ALIGN_SECANT_L       (7)       // Anchor left wheel, swing right sensor onto tape
#define P6_ALIGN_SECANT_R       (8)       // Anchor right wheel, swing left sensor onto tape


//------------------------------------------------------------------------------
// Project 6 Alternating-Wheel Alignment Parameters
//------------------------------------------------------------------------------
#define P6_STEP_OUTER_WHEEL     (4)       // Rotate outer wheel until white
#define P6_STEP_INNER_WHEEL     (5)       // Rotate inner wheel until black
#define P6_LINE_ALIGNED         (6)       // Aligned and stopped over line

#define P6_STEP_SPEED           (500)     // Motor PWM above 450 stall threshold
#define P6_MAX_WALK_CYCLES      (6)       // Number of alternating step cycles (2 or 3)
#define P6_STEP_MIN_TICKS       (5)       // 5 * 5ms = 25ms minimum step duration
#define P6_STEP_TIMEOUT_TICKS   (120)      // 50 * 5ms = 250ms safety timeout per step
#define TIME_3_5_SEC            (700)     // 700 * 5ms = 3500ms (3.5s pause)

//------------------------------------------------------------------------------
// ADC & Line Sensor Definitions (Project 6)
//------------------------------------------------------------------------------
// ADC Sequence Channels
#define ADC_CHANNEL_THUMB       (0)       // Channel A5 (Thumbwheel)
#define ADC_CHANNEL_LEFT        (1)       // Channel A2 (Left IR Detector)
#define ADC_CHANNEL_RIGHT       (2)       // Channel A3 (Right IR Detector)

// IR Emitter States
#define EMITTER_OFF             (0)
#define EMITTER_ON              (1)

// Line Detection Thresholds (10-bit ADC: 0 to 1023)
// White paper reflects IR heavily -> lower voltage (< 400 counts)
// Black tape absorbs IR -> higher voltage (> 600 counts)
#define BLACK_LINE_THRESHOLD    (900)     // Cutoff between white paper & black tape
#define WHITE_SURFACE_MAX       (800)     // Typical white surface ceiling
// Surface Position Classifications
#define LINE_NONE               (0)       // Both sensors on white paper
#define LINE_LEFT               (1)       // Left sensor on black line
#define LINE_RIGHT              (2)       // Right sensor on black line
#define LINE_CENTER             (3)       // Both sensors over black line

// Detector Identifiers
#define DETECTOR_NONE           (0)
#define DETECTOR_LEFT           (1)
#define DETECTOR_RIGHT          (2)

// Binary-Coded Decimal (BCD) Conversion Weights (Carlson's algorithm)
#define BCD_THOUSANDS_WEIGHT    (1000)
#define BCD_HUNDREDS_WEIGHT     (100)
#define BCD_TENS_WEIGHT         (10)
#define BCD_ONES_WEIGHT         (1)
#define ASCII_CHAR_OFFSET       (0x30)    // ORing with 0x30 produces ASCII digit '0'-'9'


//------------------------------------------------------------------------------
// LCD Line Character Index Positions (Eliminating Magic Numbers)
//------------------------------------------------------------------------------
#define POS_L_LABEL             (0)
#define POS_L_THOU              (1)
#define POS_L_HUND              (2)
#define POS_L_TENS              (3)
#define POS_L_ONES              (4)
#define POS_R_LABEL             (5)
#define POS_R_THOU              (6)
#define POS_R_HUND              (7)
#define POS_R_TENS              (8)
#define POS_R_ONES              (9)


//------------------------------------------------------------------------------
// Default Hardware Port Register Initializations
//------------------------------------------------------------------------------
#define PxOUT_INIT_LOW          (0x00)
#define PxDIR_INPUT_ALL         (0x00)
#define PxREN_DISABLE_ALL       (0x00)
#define PxSEL_GPIO_ALL          (0x00)

// Port 1 Initialization Values
#define P1OUT_INIT              (PxOUT_INIT_LOW)
#define P1DIR_INIT              (RED_LED | UCA0TXD)
#define P1SEL0_INIT             (A1_SEEED | V_DETECT_L | V_DETECT_R | A4_SEEED | V_THUMB | UCA0RXD | UCA0TXD)
#define P1SEL1_INIT             (A1_SEEED | V_DETECT_L | V_DETECT_R | A4_SEEED | V_THUMB)
#define P1REN_INIT              (PxREN_DISABLE_ALL)

#define PxIFG_CLEAR_ALL         (0x00)

// Port 2 Initialization Values
#define P2OUT_INIT              (SW2 | DAC_ENB | IOT_RUN_CPU)
#define P2DIR_INIT              (CHECK_BAT | IR_LED | IOT_RUN_CPU | DAC_ENB | LFXOUT)
#define P2SEL0_INIT             (PxSEL_GPIO_ALL)
#define P2SEL1_INIT             (LFXOUT | LFXIN)
#define P2REN_INIT              (SW2)
#define P2IES_INIT              (SW2)     // High-to-low edge interrupt
#define P2IFG_INIT              (PxIFG_CLEAR_ALL)
#define P2IE_INIT               (SW2)     // Enable SW2 interrupt

// Port 3 Initialization Values
#define P3OUT_INIT              (IOT_EN_CPU)
#define P3DIR_INIT              (TEST_PROBE | OA2O | SMCLK | DAC_CNTL | DAC_CNTL1 | IOT_LINK_CPU | IOT_EN_CPU)
#define P3SEL0_INIT             (OA2O | OA2N | OA2P | SMCLK | DAC_CNTL)
#define P3SEL1_INIT             (OA2O | OA2N | OA2P | DAC_CNTL)
#define P3REN_INIT              (PxREN_DISABLE_ALL)

// Port 4 Initialization Values
#define P4OUT_INIT              (RESET_LCD | SW1 | UCB1_CS_LCD)
#define P4DIR_INIT              (RESET_LCD | UCA1TXD | UCB1_CS_LCD | UCB1CLK | UCB1SIMO)
#define P4SEL0_INIT             (UCA1RXD | UCA1TXD | UCB1CLK | UCB1SIMO | UCB1SOMI)
#define P4SEL1_INIT             (PxSEL_GPIO_ALL)
#define P4REN_INIT              (SW1)
#define P4IES_INIT              (SW1)     // High-to-low edge interrupt
#define P4IFG_INIT              (PxIFG_CLEAR_ALL)
#define P4IE_INIT               (SW1)     // Enable SW1 interrupt

// Port 5 Initialization Values
#define P5OUT_INIT              (PxOUT_INIT_LOW)
#define P5DIR_INIT              (IOT_BOOT_CPU)
#define P5SEL0_INIT             (V_BAT | V_5_0 | V_DAC | V_3_3)
#define P5SEL1_INIT             (V_BAT | V_5_0 | V_DAC | V_3_3)
#define P5REN_INIT              (PxREN_DISABLE_ALL)

// Port 6 Initialization Values
#define P6OUT_INIT              (LCD_BACKLITE)
#define P6DIR_INIT              (L_FORWARD | R_FORWARD | L_REVERSE | R_REVERSE | LCD_BACKLITE | P6_5 | GRN_LED)
#define P6SEL0_INIT             (R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE)
#define P6SEL1_INIT             (PxSEL_GPIO_ALL)
#define P6REN_INIT              (PxREN_DISABLE_ALL)

#endif /* MACROS_H_ */
