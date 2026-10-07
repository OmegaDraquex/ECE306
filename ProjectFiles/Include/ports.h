//==============================================================================
// File Name:    ports.h
// Description:  This header file defines hardware port pin mappings, bitmasks,
//               and signal aliases for the MSP430FR2355 microcontroller
//               on the robot car control board.
//
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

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

// Timer B3 Compare Registers for Motor PWM
// Mapped to match physical vehicle wiring
#define RIGHT_FORWARD_SPEED     (TB3CCR4)
#define RIGHT_REVERSE_SPEED     (TB3CCR5)
#define LEFT_FORWARD_SPEED      (TB3CCR2)
#define LEFT_REVERSE_SPEED      (TB3CCR3)

#define STEP                    (2000)
#define FORWARD                 (0x00)
#define REVERSE                 (0x01)

//------------------------------------------------------------------------------
// Port 1 Pin Allocations
//------------------------------------------------------------------------------
#define RED_LED                 (0x01) // P1.0 (Launchpad Red LED)
#define A1_SEEED                (0x02) // P1.1 (Analog input A1 / Grove header)
#define V_DETECT_L              (0x04) // P1.2 (Analog input A2 / Left IR detector)
#define V_DETECT_R              (0x08) // P1.3 (Analog input A3 / Right IR detector)
#define A4_SEEED                (0x10) // P1.4 (Analog input A4 / Grove header)
#define V_THUMB                 (0x20) // P1.5 (Analog input A5 / Thumbwheel potentiometer)
#define UCA0RXD                 (0x40) // P1.6 (eUSCI_A0 UART RX)
#define UCA0TXD                 (0x80) // P1.7 (eUSCI_A0 UART TX)

//------------------------------------------------------------------------------
// Port 2 Pin Allocations
//------------------------------------------------------------------------------
#define SLOW_CLK                (0x01) // P2.0 (Slow clock test point)
#define CHECK_BAT               (0x02) // P2.1 (Battery voltage divider enable)
#define IR_LED                  (0x04) // P2.2 (Center IR emitter LED drive)
#define SW2                     (0x08) // P2.3 (Launchpad Switch 2, active low)
#define IOT_RUN_CPU             (0x10) // P2.4 (IoT processor run control)
#define DAC_ENB                 (0x20) // P2.5 (DAC / Boost converter enable)
#define LFXOUT                  (0x40) // P2.6 (32.768 kHz crystal output)
#define LFXIN                   (0x80) // P2.7 (32.768 kHz crystal input)

//------------------------------------------------------------------------------
// Port 3 Pin Allocations
//------------------------------------------------------------------------------
#define TEST_PROBE              (0x01) // P3.0 (Test probe monitor output)
#define OA2O                    (0x02) // P3.1 (OpAmp OA2 output / DAC_CNTL)
#define DAC_CNTL_2              (0x02) // P3.1 alias
#define DAC_CNTL                (0x02) // P3.1 alias
#define OA2N                    (0x04) // P3.2 (OpAmp OA2 inverting input)
#define OA2P                    (0x08) // P3.3 (OpAmp OA2 non-inverting input)
#define SMCLK                   (0x10) // P3.4 (SMCLK clock output)
#define OA3O                    (0x20) // P3.5 (OpAmp OA3 output / DAC_CNTL1)
#define DAC_CNTL_3              (0x20) // P3.5 alias
#define DAC_CNTL1               (0x20) // P3.5 alias
#define IOT_LINK_CPU            (0x40) // P3.6 (IoT link status input)
#define IOT_EN_CPU              (0x80) // P3.7 (IoT module power enable)

//------------------------------------------------------------------------------
// Port 4 Pin Allocations
//------------------------------------------------------------------------------
#define RESET_LCD               (0x01) // P4.0 (LCD hardware reset, active low)
#define SW1                     (0x02) // P4.1 (Launchpad Switch 1, active low)
#define UCA1RXD                 (0x04) // P4.2 (Backchannel UART RX)
#define UCA1TXD                 (0x08) // P4.3 (Backchannel UART TX)
#define UCB1_CS_LCD             (0x10) // P4.4 (LCD SPI chip select, active low)
#define UCB1CLK                 (0x20) // P4.5 (LCD SPI clock)
#define UCB1SIMO                (0x40) // P4.6 (LCD SPI SIMO)
#define UCB1SOMI                (0x80) // P4.7 (LCD SPI SOMI)

//------------------------------------------------------------------------------
// Port 5 Pin Allocations
//------------------------------------------------------------------------------
#define V_BAT                   (0x01) // P5.0 (Analog input A8 / battery monitor)
#define V_5_0                   (0x02) // P5.1 (Analog input A9 / 5V rail monitor)
#define V_DAC                   (0x04) // P5.2 (Analog input A10 / DAC voltage monitor)
#define V_3_3                   (0x08) // P5.3 (Analog input A11 / 3.3V rail monitor)
#define IOT_BOOT_CPU            (0x10) // P5.4 (IoT boot configuration)

//------------------------------------------------------------------------------
// Port 6 Pin Allocations
//------------------------------------------------------------------------------
#define LCD_BACKLITE            (0x01) // P6.0 (LCD backlight drive output)
#define R_FORWARD               (0x02) // P6.1 (Right motor forward PWM - TB3.2)
#define R_REVERSE               (0x04) // P6.2 (Right motor reverse PWM - TB3.3)
#define L_FORWARD               (0x08) // P6.3 (Left motor forward PWM - TB3.4)
#define L_REVERSE               (0x10) // P6.4 (Left motor reverse PWM - TB3.5)
#define P6_5                    (0x20) // P6.5 (General output)
#define GRN_LED                 (0x40) // P6.6 (Launchpad Green LED)

#endif /* PORTS_H_ */
