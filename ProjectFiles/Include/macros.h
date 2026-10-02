#ifndef MACROS_H
#define MACROS_H
#include "Include/ports.h"

#define ALWAYS                  (1)
#define RESET_STATE             (0)
#define RED_LED                 (0x01)    // RED LED 0 (P1.0)
#define GRN_LED                 (0x40)    // GREEN LED 1 (P6.6)
#define TEST_PROBE              (0x01)    // TEST PROBE (P3.0)
#define TRUE                    (0x01)
#define FALSE                   (0x00)
#define MCLK_FREQ_MHZ           (8)       // MCLK = 8MHz
#define CLEAR_REGISTER          (0x0000)

// Display formatting
#define BLANK_SPACE             (' ')
#define MAX_CHARS               (11)
#define LAST_CHAR_INDEX         (10)
#define DISPLAY_LINES           (4)
#define LINE_1                  (0)
#define LINE_2                  (1)
#define LINE_3                  (2)
#define LINE_4                  (3)
#define FIRST_CHAR              (0)

// --- Timer B0 Timing Definitions (5 ms base tick) ---
#define TIMER_B0_CCR0_5MS       (4999)    // 5000 counts at 1MHz = 5ms
#define DISPLAY_TICKS_200MS     (40)      // 40 * 5ms = 200ms
#define TICKS_PER_SECOND        (200)     // 200 * 5ms = 1000ms (1.0 sec)

#define TIME_1_SEC              (1 * TICKS_PER_SECOND) // 200 ticks
#define TIME_2_SEC              (2 * TICKS_PER_SECOND) // 400 ticks
#define TIME_3_SEC              (3 * TICKS_PER_SECOND) // 600 ticks

// --- Project 5 State Machine States ---
#define P5_WAIT_START           (0)
#define P5_FWD_1                (1)
#define P5_PAUSE_1              (2)
#define P5_REV_2                (3)
#define P5_PAUSE_2              (4)
#define P5_FWD_2                (5)
#define P5_PAUSE_3              (6)
#define P5_SPIN_CW              (7)
#define P5_PAUSE_4              (8)
#define P5_SPIN_CCW             (9)
#define P5_PAUSE_5              (10)
#define P5_DONE                 (11)

// --- Motor PWM Configuration ---
#define PWM_PERIOD              (1000)

// Motor Speeds
#define FWD_SPEED_RIGHT         (620)
#define FWD_SPEED_LEFT          (620)
#define REV_SPEED_RIGHT         (620)
#define REV_SPEED_LEFT          (620)
#define SPIN_SPEED_RIGHT        (600)
#define SPIN_SPEED_LEFT         (600)

//------------------------------------------------------------------------------
// Register State & Configuration Macros (ports.c)
//------------------------------------------------------------------------------
#define PxOUT_INIT_LOW          (0x00)
#define PxDIR_INPUT_ALL         (0x00)
#define PxREN_DISABLE_ALL       (0x00)
#define PxSEL_GPIO_ALL          (0x00)

#define P1OUT_INIT              (PxOUT_INIT_LOW)
#define P1DIR_INIT              (RED_LED | UCA0TXD)
#define P1SEL0_INIT             (A1_SEEED | V_DETECT_L | V_DETECT_R | A4_SEEED | V_THUMB | UCA0RXD | UCA0TXD)
#define P1SEL1_INIT             (A1_SEEED | V_DETECT_L | V_DETECT_R | A4_SEEED | V_THUMB)
#define P1REN_INIT              (PxREN_DISABLE_ALL)

#define P2OUT_INIT              (SW2 | DAC_ENB | IOT_RUN_CPU)
#define P2DIR_INIT              (CHECK_BAT | IR_LED | IOT_RUN_CPU | DAC_ENB | LFXOUT)
#define P2SEL0_INIT             (PxSEL_GPIO_ALL)
#define P2SEL1_INIT             (LFXOUT | LFXIN)
#define P2REN_INIT              (SW2)

#define P3OUT_INIT              (IOT_EN_CPU)
#define P3DIR_INIT              (TEST_PROBE | OA2O | SMCLK | DAC_CNTL | DAC_CNTL1 | IOT_LINK_CPU | IOT_EN_CPU)
#define P3SEL0_INIT             (TEST_PROBE | OA2O | OA2N | OA2P | SMCLK | DAC_CNTL)
#define P3SEL1_INIT             (OA2O | OA2N | OA2P | DAC_CNTL)
#define P3REN_INIT              (PxREN_DISABLE_ALL)

#define P4OUT_INIT              (RESET_LCD | SW1 | UCB1_CS_LCD)
#define P4DIR_INIT              (RESET_LCD | UCA1TXD | UCB1_CS_LCD | UCB1CLK | UCB1SIMO)
#define P4SEL0_INIT             (UCA1RXD | UCA1TXD | UCB1CLK | UCB1SIMO | UCB1SOMI)
#define P4SEL1_INIT             (PxSEL_GPIO_ALL)
#define P4REN_INIT              (SW1)

#define P5OUT_INIT              (PxOUT_INIT_LOW)
#define P5DIR_INIT              (IOT_BOOT_CPU)
#define P5SEL0_INIT             (V_BAT | V_5_0 | V_DAC | V_3_3)
#define P5SEL1_INIT             (V_BAT | V_5_0 | V_DAC | V_3_3)
#define P5REN_INIT              (PxREN_DISABLE_ALL)

#define P6OUT_INIT              (PxOUT_INIT_LOW)
#define P6DIR_INIT              (L_FORWARD | R_FORWARD | L_REVERSE | R_REVERSE | LCD_BACKLITE | P6_5 | GRN_LED)
#define P6SEL0_INIT             (R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE)
#define P6SEL1_INIT             (PxSEL_GPIO_ALL)
#define P6REN_INIT              (PxREN_DISABLE_ALL)

#endif // MACROS_H