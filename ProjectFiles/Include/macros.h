//==============================================================================
// File Name:    macros.h
// Description:  Central header file containing global project macros, constants,
//               pin masks, timing parameters, and state machine states.
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#ifndef MACROS_H_
#define MACROS_H_

#include "Include/ports.h"

//------------------------------------------------------------------------------
// General Definitions
//------------------------------------------------------------------------------
#define ALWAYS                  (1)
#define RESET_STATE             (0)
#define TRUE                    (0x01)
#define FALSE                   (0x00)
#define NO_MOVE                 (0)
#define MCLK_FREQ_MHZ           (8)       // MCLK = 8MHz
#define CLEAR_REGISTER          (0x0000)

// LEDs & Test Probe
#define RED_LED                 (0x01)    // P1.0
#define GRN_LED                 (0x40)    // P6.6
#define TEST_PROBE              (0x01)    // P3.0

// Display Buffer Formatting
#define BLANK_SPACE             (' ')
#define MAX_CHARS               (11)
#define LAST_CHAR_INDEX         (10)
#define DISPLAY_LINES           (4)
#define LINE_1                  (0)
#define LINE_2                  (1)
#define LINE_3                  (2)
#define LINE_4                  (3)
#define FIRST_CHAR              (0)

//------------------------------------------------------------------------------
// Timer B0 Timing Definitions (5 ms base tick)
//------------------------------------------------------------------------------
#define TB0CCR0_INTERVAL        (2500) // 8,000,000 / 2 / 8 / (1 / 5msec)
#define DISPLAY_TICKS_200MS     (40)      // 40 * 5ms = 200ms display refresh
#define TICKS_PER_SECOND        (200)     // 200 * 5ms = 1000ms (1.0 sec)

#define TIME_1_SEC              (1 * TICKS_PER_SECOND) // 200 ticks
#define TIME_2_SEC              (2 * TICKS_PER_SECOND) // 400 ticks
#define TIME_3_SEC              (3 * TICKS_PER_SECOND) // 600 ticks
#define STOPTIMER               (0)
#define TIMERSTART              (0)
#define STARTCOUNT              (0)
#define TIMECHANGEINIT          (1)
#define GREENLEDBLINKRATE       (100)

//------------------------------------------------------------------------------
// Shape & Event Definitions (Required by switch.c and init.c)
//------------------------------------------------------------------------------
#define NONE                    ('N')
#define STRAIGHT                ('L')
#define CIRCLE                  ('C')
#define FIGURE8                 ('F')
#define TRIANGLE                ('T')
#define STRAIGHT_TEST           ('A')
#define WHEEL_TEST              ('P')
#define PROJECT5_RUN            ('5')

// Legacy Step States
#define WAIT                    ('W')
#define START                   ('S')
#define RUN                     ('R')
#define END                     ('E')

#define WAITING2START           (50)
#define WHEEL_COUNT_TIME        (10)

// Project 4 Calibration Constants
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
#define P5_WAIT_START           (0)  // Alias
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
// Motor PWM Configuration (Timer B3)
//------------------------------------------------------------------------------
#define PWM_PERIOD              (1000)

#define FWD_SPEED_RIGHT         (950)
#define FWD_SPEED_LEFT          (950)
#define REV_SPEED_RIGHT         (950)
#define REV_SPEED_LEFT          (950)
#define SPIN_SPEED_RIGHT        (950)
#define SPIN_SPEED_LEFT         (950)

//------------------------------------------------------------------------------
// Port Register Configurations
//------------------------------------------------------------------------------
#define PxOUT_INIT_LOW          (0x00)
#define PxDIR_INPUT_ALL         (0x00)
#define PxREN_DISABLE_ALL       (0x00)
#define PxSEL_GPIO_ALL          (0x00)

// Port 1
#define P1OUT_INIT              (PxOUT_INIT_LOW)
#define P1DIR_INIT              (RED_LED | UCA0TXD)
#define P1SEL0_INIT             (A1_SEEED | V_DETECT_L | V_DETECT_R | A4_SEEED | V_THUMB | UCA0RXD | UCA0TXD)
#define P1SEL1_INIT             (A1_SEEED | V_DETECT_L | V_DETECT_R | A4_SEEED | V_THUMB)
#define P1REN_INIT              (PxREN_DISABLE_ALL)

// Port 2
#define P2OUT_INIT              (SW2 | DAC_ENB | IOT_RUN_CPU)
#define P2DIR_INIT              (CHECK_BAT | IR_LED | IOT_RUN_CPU | DAC_ENB | LFXOUT)
#define P2SEL0_INIT             (PxSEL_GPIO_ALL)
#define P2SEL1_INIT             (LFXOUT | LFXIN)
#define P2REN_INIT              (SW2)

// Port 3
#define P3OUT_INIT              (IOT_EN_CPU)
#define P3DIR_INIT              (TEST_PROBE | OA2O | SMCLK | DAC_CNTL | DAC_CNTL1 | IOT_LINK_CPU | IOT_EN_CPU)
#define P3SEL0_INIT             (TEST_PROBE | OA2O | OA2N | OA2P | SMCLK | DAC_CNTL)
#define P3SEL1_INIT             (OA2O | OA2N | OA2P | DAC_CNTL)
#define P3REN_INIT              (PxREN_DISABLE_ALL)

// Port 4
#define P4OUT_INIT              (RESET_LCD | SW1 | UCB1_CS_LCD)
#define P4DIR_INIT              (RESET_LCD | UCA1TXD | UCB1_CS_LCD | UCB1CLK | UCB1SIMO)
#define P4SEL0_INIT             (UCA1RXD | UCA1TXD | UCB1CLK | UCB1SIMO | UCB1SOMI)
#define P4SEL1_INIT             (PxSEL_GPIO_ALL)
#define P4REN_INIT              (SW1)

// Port 5
#define P5OUT_INIT              (PxOUT_INIT_LOW)
#define P5DIR_INIT              (IOT_BOOT_CPU)
#define P5SEL0_INIT             (V_BAT | V_5_0 | V_DAC | V_3_3)
#define P5SEL1_INIT             (V_BAT | V_5_0 | V_DAC | V_3_3)
#define P5REN_INIT              (PxREN_DISABLE_ALL)

// Port 6
#define P6OUT_INIT              (PxOUT_INIT_LOW)
#define P6DIR_INIT              (L_FORWARD | R_FORWARD | L_REVERSE | R_REVERSE | LCD_BACKLITE | P6_5 | GRN_LED)
#define P6SEL0_INIT             (R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE)
#define P6SEL1_INIT             (PxSEL_GPIO_ALL)
#define P6REN_INIT              (PxREN_DISABLE_ALL)

#endif /* MACROS_H_ */
