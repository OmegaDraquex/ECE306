//==============================================================================
// File Name: ports.h
// Description: Hardware port pin mappings, bitmasks, and signal aliases for the
//              MSP430FR2355 microcontroller on the ECE 306 robot car control
//              board (Fall 2026 schematic).
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#ifndef PORTS_H_
#define PORTS_H_

//------------------------------------------------------------------------------
// General Hardware Definitions
//------------------------------------------------------------------------------
#define FALSE                  (0x00)
#define TRUE                   (0x01)
#define MOTOR                  (0x00)
#define SMCLK_OFF              (0x00)
#define SMCLK_ON               (0x01)
#define PORTS                  (0x00)
#define PWM_MODE               (0x01)
#define WHEEL_OFF              (0x00)
#define WHEEL_PERIOD           (10000)

//------------------------------------------------------------------------------
// Timer B3 Capture/Compare Registers for Motor PWM
// Mapped to match physical vehicle H-Bridge wiring
//------------------------------------------------------------------------------
#define RIGHT_FORWARD_SPEED    (TB3CCR4)
#define RIGHT_REVERSE_SPEED    (TB3CCR5)
#define LEFT_FORWARD_SPEED     (TB3CCR2)
#define LEFT_REVERSE_SPEED     (TB3CCR3)
#define LCD_BACKLITE_SPEED     (TB3CCR1)

#define STEP                   (2000)
#define FORWARD                (0x00)
#define REVERSE                (0x01)

//------------------------------------------------------------------------------
// Port 1 Pin Allocations
//------------------------------------------------------------------------------
#define RED_LED                (0x01) // P1.0: LaunchPad Red LED
#define A1_SEEED               (0x02) // P1.1: Analog input A1 (Grove header)
#define V_DETECT_L             (0x04) // P1.2: Analog input A2 (Left IR detector)
#define V_DETECT_R             (0x08) // P1.3: Analog input A3 (Right IR detector)
#define A4_SEEED               (0x10) // P1.4: Analog input A4 (Grove header)
#define V_THUMB                (0x20) // P1.5: Analog input A5 (Thumbwheel pot)
#define UCA0RXD                (0x40) // P1.6: eUSCI_A0 UART RX
#define UCA0TXD                (0x80) // P1.7: eUSCI_A0 UART TX

//------------------------------------------------------------------------------
// Port 2 Pin Allocations
//------------------------------------------------------------------------------
#define SLOW_CLK               (0x01) // P2.0: Slow clock monitor
#define CHECK_BAT              (0x02) // P2.1: Battery check sense enable
#define IR_LED                 (0x04) // P2.2: Center IR emitter LED drive
#define SW2                    (0x08) // P2.3: Pushbutton Switch 2 (active low)
#define IOT_RUN_CPU            (0x10) // P2.4: IoT module run indicator
#define DAC_ENB                (0x20) // P2.5: DAC power board LT1935 enable
#define LFXOUT                 (0x40) // P2.6: 32.768 kHz crystal output
#define LFXIN                  (0x80) // P2.7: 32.768 kHz crystal input

//------------------------------------------------------------------------------
// Port 3 Pin Allocations
//------------------------------------------------------------------------------
#define TEST_PROBE             (0x01) // P3.0: Oscilloscope loop test probe
#define OA2O                   (0x02) // P3.1: OpAmp OA2 output
#define DAC_CNTL_2             (0x02) // P3.1 alias
#define OA2N                   (0x04) // P3.2: OpAmp OA2 inverting input
#define OA2P                   (0x08) // P3.3: OpAmp OA2 non-inverting input
#define SMCLK                  (0x10) // P3.4: SMCLK clock output
#define OA3O                   (0x20) // P3.5: OpAmp OA3 output / SAC3 DAC_CNTL
#define DAC_CNTL_3             (0x20) // P3.5 alias
#define DAC_CNTL               (0x20) // P3.5: SAC3 DAC output to LT1935 FB_DAC
#define DAC_CNTL1              (0x02) // P3.1 legacy alias
#define IOT_LINK_CPU           (0x40) // P3.6: IoT link status input
#define IOT_EN_CPU             (0x80) // P3.7: IoT module enable output

//------------------------------------------------------------------------------
// Port 4 Pin Allocations
//------------------------------------------------------------------------------
#define RESET_LCD              (0x01) // P4.0: LCD hardware reset (active low)
#define SW1                    (0x02) // P4.1: Pushbutton Switch 1 (active low)
#define UCA1RXD                (0x04) // P4.2: Backchannel USB UART RX
#define UCA1TXD                (0x08) // P4.3: Backchannel USB UART TX
#define UCB1_CS_LCD            (0x10) // P4.4: LCD SPI chip select (active low)
#define UCB1CLK                (0x20) // P4.5: LCD SPI clock
#define UCB1SIMO               (0x40) // P4.6: LCD SPI SIMO
#define UCB1SOMI               (0x80) // P4.7: LCD SPI SOMI

//------------------------------------------------------------------------------
// Port 5 Pin Allocations
//------------------------------------------------------------------------------
#define V_BAT                  (0x01) // P5.0: Analog input A8 (Battery monitor)
#define V_5_0                  (0x02) // P5.1: Analog input A9 (5V rail monitor)
#define V_DAC                  (0x04) // P5.2: Analog input A10 (DAC rail monitor)
#define V_3_3                  (0x08) // P5.3: Analog input A11 (3.3V rail monitor)
#define IOT_BOOT_CPU           (0x10) // P5.4: IoT boot control

//------------------------------------------------------------------------------
// Port 6 Pin Allocations
//------------------------------------------------------------------------------
#define LCD_BACKLITE           (0x01) // P6.0: LCD backlight control
#define R_FORWARD              (0x02) // P6.1: Motor PWM output
#define R_REVERSE              (0x04) // P6.2: Motor PWM output
#define L_FORWARD              (0x08) // P6.3: Motor PWM output
#define L_REVERSE              (0x10) // P6.4: Motor PWM output
#define P6_5                   (0x20) // P6.5: Unused GPIO output low
#define GRN_LED                (0x40) // P6.6: LaunchPad Green LED

#endif /* PORTS_H_ */
