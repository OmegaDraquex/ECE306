//==============================================================================
// File Name:    macros.h
// Description:  Central header file containing global project macros, constants, and system configurations.
//
// Author:       Anthony Bianchi
// Date:         September 2026
// Built with:   Code Composer Studio v12+
// Globals:      None
//==============================================================================

//------------------------------------------------------------------------------
// Useful definitions
//------------------------------------------------------------------------------
// Common project constants: ALWAYS, RESET_STATE, LED bits, timing states, and
// GPIO port initialization masks used by startup and control logic.
//------------------------------------------------------------------------------

#ifndef MACROS_H
#define MACROS_H
#include "Include/ports.h"

#define ALWAYS (1)
#define RESET_STATE (0)
#define RED_LED (0x01)    // RED LED 0
#define GRN_LED (0x40)    // GREEN LED 1
#define TEST_PROBE (0x01) // 0 TEST PROBE
#define TRUE (0x01)       //
#define MCLK_FREQ_MHZ (8) // MCLK = 8MHz
#define CLEAR_REGISTER (0X0000)
#define NO_MOVE (0)
#define BLANK_SPACE      (' ')  // Space character to clear display garbage
#define MAX_CHARS        (11)   // Total buffer size per line including null terminator
#define LAST_CHAR_INDEX  (10)   // Array index for the null terminator
#define FALSE (0x00)



#define MCLK_FREQ_MHZ (8) // MCLK = 8MHz
#define CLEAR_REGISTER (0X0000)
#define NO_MOVE (0)

// Display
#define DISPLAY_LINES   (4)
#define LINE_1          (0)
#define LINE_2          (1)
#define LINE_3          (2)
#define LINE_4          (3)
#define FIRST_CHAR      (0)


// Carslon State Machine
#define TIME_SEQ_STATE_1 (250)
#define TIME_SEQ_STATE_2 (200)
#define TIME_SEQ_STATE_3 (150)
#define TIME_SEQ_STATE_4 (100)
#define TIME_SEQ_STATE_5 (50)
//

// STATES
#define NONE    ('N')
#define STRAIGHT ('L')
#define CIRCLE  ('C')
#define FIGURE8 ('F')
#define TRIANGLE ('T')
#define STRAIGHT_TEST ('A')
#define WHEEL_TEST ('P')
#define WAIT ('W')
#define START ('S')
#define RUN ('R')
#define END ('E')

#define PWM_PERIOD                (1000)
#define WHEEL_COUNT_TIME          (10)

// --- Straight Calibration ---
// Scaled above 550 ground breakout threshold with 1.2x left-side bias compensation
#define RIGHT_PWM_STRAIGHT        (620)
#define LEFT_PWM_STRAIGHT         (620)
#define TRAVEL_DISTANCE           (33)

// --- Circle & Figure-8 ---
// Right wheel at ground friction floor (550), Left wheel near ceiling (950) for maximum differential curvature
#define RIGHT_PWM_CIRCLE          (525)
#define LEFT_PWM_CIRCLE           (950)
#define CIRCLE_DISTANCE           (119)

// --- Triangle ---
// Scaled for increased linear velocity and pivot turn speed at 1.2x bias ratio
#define RIGHT_PWM_TRIANGLE        (620)
#define LEFT_PWM_TRIANGLE         (620)
#define RIGHT_PWM_TRIANGLE_TURN   (0)
#define TRIANGLE_LEG              (38)
#define TRIANGLE_TURN             (52)

#define WAITING2START             (50)

// --- Acceleration / Diagnostics ---
#define ACCEL_SPEED_START         (550)
#define ACCEL_SPEED_MAX           (950)
#define ACCEL_SPEED_STEP          (50)
#define ACCEL_STEP_TIME           (20)


// --- HW 5 Additions ---
#define USE_GPIO  (0x00)
#define USE_SMCLK (0x01)
// ----------------------





//------------------------------------------------------------------------------
// Register State & Configuration Macros (ports.c)
//------------------------------------------------------------------------------
#define PxOUT_INIT_LOW          (0x00)
#define PxDIR_INPUT_ALL         (0x00)
#define PxREN_DISABLE_ALL       (0x00)
#define PxSEL_GPIO_ALL          (0x00)

// Port 1 Register Configurations
#define P1OUT_INIT              (PxOUT_INIT_LOW)
#define P1DIR_INIT              (RED_LED | UCA0TXD)
#define P1SEL0_INIT             (A1_SEEED | V_DETECT_L | V_DETECT_R | A4_SEEED | V_THUMB | UCA0RXD | UCA0TXD)
#define P1SEL1_INIT             (A1_SEEED | V_DETECT_L | V_DETECT_R | A4_SEEED | V_THUMB)
#define P1REN_INIT              (PxREN_DISABLE_ALL)

// Port 2 Register Configurations (RESET_LCD moved to Port 4)
#define P2OUT_INIT              (SW2 | DAC_ENB | IOT_RUN_CPU)
#define P2DIR_INIT              (CHECK_BAT | IR_LED | IOT_RUN_CPU | DAC_ENB | LFXOUT)
#define P2SEL0_INIT             (PxSEL_GPIO_ALL)
#define P2SEL1_INIT             (LFXOUT | LFXIN)
#define P2REN_INIT              (SW2)

// Port 3 Register Configurations (Added DAC_CNTL1 / DAC_CNTL_3)
#define P3OUT_INIT              (IOT_EN_CPU)
#define P3DIR_INIT              (TEST_PROBE | OA2O | SMCLK | DAC_CNTL | DAC_CNTL1 | IOT_LINK_CPU | IOT_EN_CPU)
#define P3SEL0_INIT             (TEST_PROBE | OA2O | OA2N | OA2P | SMCLK | DAC_CNTL)
#define P3SEL1_INIT             (OA2O | OA2N | OA2P | DAC_CNTL)
#define P3REN_INIT              (PxREN_DISABLE_ALL)

// Port 4 Register Configurations (Added RESET_LCD, Removed DAC_CNTL1)
#define P4OUT_INIT              (RESET_LCD | SW1 | UCB1_CS_LCD)
#define P4DIR_INIT              (RESET_LCD | UCA1TXD | UCB1_CS_LCD | UCB1CLK | UCB1SIMO)
#define P4SEL0_INIT             (UCA1RXD | UCA1TXD | UCB1CLK | UCB1SIMO | UCB1SOMI)
#define P4SEL1_INIT             (PxSEL_GPIO_ALL)
#define P4REN_INIT              (SW1)

// Port 5 Register Configurations
#define P5OUT_INIT              (PxOUT_INIT_LOW)
#define P5DIR_INIT              (IOT_BOOT_CPU)
#define P5SEL0_INIT             (V_BAT | V_5_0 | V_DAC | V_3_3)
#define P5SEL1_INIT             (V_BAT | V_5_0 | V_DAC | V_3_3)
#define P5REN_INIT              (PxREN_DISABLE_ALL)

// Port 6 Register Configurations
#define P6OUT_INIT              (PxOUT_INIT_LOW)
#define P6DIR_INIT              (L_FORWARD | R_FORWARD | L_REVERSE | R_REVERSE | LCD_BACKLITE | P6_5 | GRN_LED)
#define P6SEL0_INIT             (R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE)
#define P6SEL1_INIT             (PxSEL_GPIO_ALL)
#define P6REN_INIT              (PxREN_DISABLE_ALL)

#endif
