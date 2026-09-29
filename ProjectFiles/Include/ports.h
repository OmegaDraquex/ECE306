//==============================================================================
// File Name:    ports.h
// Description:  This header file contains port pin definitions and hardware
//               mask macros corresponding to the MSP430FR2355 schematic and
//               Control Board interconnect headers.
//
// Author:       Anthony Bianchi
// Date:         September 2026
// Built with:   Code Composer Studio v12+
// Globals:      None
//==============================================================================

//------------------------------------------------------------------------------
// Useful definitions
//------------------------------------------------------------------------------
// Board pin aliases used by the MSP430 startup code: LEDs, switches, SPI pins,
// motor outputs, and the LCD control lines.
//------------------------------------------------------------------------------

#ifndef PORTS_H_
#define PORTS_H_

//------------------------------------------------------------------------------
// General Definitions
//------------------------------------------------------------------------------
#define FALSE                   (0x00)
#define TRUE                    (0x01)
#define MOTOR                   (0x00)
#define SMCLK_OFF               (0x00)
#define SMCLK_ON                (0x01)
#define PORTS                   (0x00)
#define PWM_MODE                (0x01)
#define WHEEL_OFF               (0x00)
#define WHEEL_PERIOD            (10000)
// Swapped to match physical reality
#define RIGHT_FORWARD_SPEED     (TB3CCR4)
#define RIGHT_REVERSE_SPEED     (TB3CCR5)
#define LEFT_FORWARD_SPEED      (TB3CCR2)
#define LEFT_REVERSE_SPEED      (TB3CCR3)

#define STEP                    (2000)
#define FORWARD                 (0x00)
#define REVERSE                 (0x01)



//------------------------------------------------------------------------------
// Port 1 Pins
//------------------------------------------------------------------------------
#define RED_LED                 (0x01) // P1.0 (on Launchpad)
#define A1_SEEED                (0x02) // P1.1 (J3 Pin 8)
#define V_DETECT_L              (0x04) // P1.2 (J1 Pin 10)
#define V_DETECT_R              (0x08) // P1.3 (J1 Pin 9)
#define A4_SEEED                (0x10) // P1.4 (J3 Pin 3)
#define V_THUMB                 (0x20) // P1.5 (J1 Pin 2)
#define UCA0RXD                 (0x40) // P1.6 (J1 Pin 3)
#define UCA0TXD                 (0x80) // P1.7 (J1 Pin 4)

//------------------------------------------------------------------------------
// Port 2 Pins
//------------------------------------------------------------------------------
#define SLOW_CLK                (0x01) // P2.0 (J2 Pin 2)
#define CHECK_BAT               (0x02) // P2.1 (J4 Pin 1)
#define IR_LED                  (0x04) // P2.2 (J2 Pin 3)
#define SW2                     (0x08) // P2.3 (on Launchpad)
#define IOT_RUN_CPU             (0x10) // P2.4 (J4 Pin 8)
#define DAC_ENB                 (0x20) // P2.5 (J2 Pin 9)
#define LFXOUT                  (0x40) // P2.6 (Crystal XOUT)
#define LFXIN                   (0x80) // P2.7 (Crystal XIN)

//------------------------------------------------------------------------------
// Port 3 Pins
//------------------------------------------------------------------------------
#define TEST_PROBE              (0x01) // P3.0 (J2 Pin 10)
#define OA2O                    (0x02) // P3.1 (Pin 46 / J3 Pin 10 - OA2O)
#define DAC_CNTL_2              (0x02) // P3.1 alias
#define DAC_CNTL                (0x02) // P3.1 alias for ports.c

#define OA2N                    (0x04) // P3.2 (J4 Pin 10 - OA2-)
#define OA2P                    (0x08) // P3.3 (J4 Pin 9  - OA2+)
#define SMCLK                   (0x10) // P3.4 (J1 Pin 8)

#define OA3O                    (0x20) // P3.5 (Pin 37 / J3 Pin 9 - OA3O)
#define DAC_CNTL_3              (0x20) // P3.5 alias
#define DAC_CNTL1               (0x20) // P3.5 alias for ports.c

#define IOT_LINK_CPU            (0x40) // P3.6 (J1 Pin 5)
#define IOT_EN_CPU              (0x80) // P3.7 (J4 Pin 7)

//------------------------------------------------------------------------------
// Port 4 Pins
//------------------------------------------------------------------------------
#define RESET_LCD               (0x01) // P4.0 (J2 Pin 4)
#define SW1                     (0x02) // P4.1 (on Launchpad)
#define UCA1RXD                 (0x04) // P4.2 (Backchannel UART RX)
#define UCA1TXD                 (0x08) // P4.3 (Backchannel UART TX)
#define UCB1_CS_LCD             (0x10) // P4.4 (J2 Pin 8)
#define UCB1CLK                 (0x20) // P4.5 (J1 Pin 7 - SPI Clock)
#define UCB1SIMO                (0x40) // P4.6 (J2 Pin 6 - SPI SIMO)
#define UCB1SOMI                (0x80) // P4.7 (J2 Pin 7 - SPI SOMI)

//------------------------------------------------------------------------------
// Port 5 Pins
//------------------------------------------------------------------------------
#define V_BAT                   (0x01) // P5.0 (J3 Pin 6)
#define V_5_0                   (0x02) // P5.1 (J3 Pin 5)
#define V_DAC                   (0x04) // P5.2 (J1 Pin 6)
#define V_3_3                   (0x08) // P5.3 (J3 Pin 4)
#define IOT_BOOT_CPU            (0x10) // P5.4 (J3 Pin 7)

//------------------------------------------------------------------------------
// Port 6 Pins
//------------------------------------------------------------------------------
#define LCD_BACKLITE            (0x01) // P6.0 (J4 Pin 2)
#define R_FORWARD               (0x02) // P6.1 (J4 Pin 3)
#define R_REVERSE               (0x04) // P6.2 (J4 Pin 4)
#define L_FORWARD               (0x08) // P6.3 (J4 Pin 5)
#define L_REVERSE               (0x10) // P6.4 (J4 Pin 6)
#define P6_5                    (0x20) // P6.5 (Pin 17)
#define GRN_LED                 (0x40) // P6.6 (on Launchpad)



#endif /* PORTS_H_ */
