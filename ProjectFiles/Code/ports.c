#include "msp430.h"
#include "Include/ports.h"
#include "Include/functions.h"

void Init_Ports(void);  // This calls the rest of the initialization functions
void Init_Port_1(void); // This function will initialize all pins in port 1.
void Init_Port_2(void); // This function will initialize all pins in port 2.
void Init_Port_3(void); // This function will initialize all pins in port 3.
void Init_Port_4(void); // This function will initialize all pins in port 4.
void Init_Port_5(void); // This function will initialize all pins in port 5.
void Init_Port_6(void); // This function will initialize all pins in port 6.

void Init_Ports(void)
{
  Init_Port_1();
  Init_Port_2();
  Init_Port_3();
  Init_Port_4();
  Init_Port_5();
  Init_Port_6();
}

void Init_Port_1(void)
{
  P1OUT = 0x00;
  P1DIR = (RED_LED | UCA0TXD);
  P1SEL0 = (A1_SEEED | V_DETECT_L | V_DETECT_R | A4_SEEED | V_THUMB | UCA0RXD | UCA0TXD);
  P1SEL1 = (A1_SEEED | V_DETECT_L | V_DETECT_R | A4_SEEED | V_THUMB);
  P1REN = 0x00;
}

void Init_Port_2(void)
{
  P2OUT = (RESET_LCD | SW2);
  P2DIR = (RESET_LCD | CHECK_BAT | IR_LED | IOT_RUN_CPU | DAC_ENB | LFXOUT);
  P2SEL0 = 0x00;
  P2SEL1 = (LFXOUT | LFXIN);
  P2REN = SW2;
}

void Init_Port_3(void)
{
  P3OUT = 0x00;
  P3DIR = (TEST_PROBE | OA2O | SMCLK | DAC_CNTL | IOT_LINK_CPU | IOT_EN_CPU);
  P3SEL0 = (TEST_PROBE | OA2O | OA2N | OA2P | SMCLK | DAC_CNTL);
  P3SEL1 = (OA2O | OA2N | OA2P | DAC_CNTL);
  P3REN = 0x00;
}

void Init_Port_4(void)
{
  P4OUT = (SW1 | UCB1_CS_LCD);
  P4DIR = (DAC_CNTL1 | UCA1TXD | UCB1_CS_LCD | UCB1CLK | UCB1SIMO);
  P4SEL0 = (UCA1RXD | UCA1TXD | UCB1CLK | UCB1SIMO | UCB1SOMI);
  P4SEL1 = 0x00;
  P4REN = SW1;
}

void Init_Port_5(void)
{
  P5OUT = 0x00;
  P5DIR = IOT_BOOT_CPU;
  P5SEL0 = (V_BAT | V_5_0 | V_DAC | V_3_3);
  P5SEL1 = (V_BAT | V_5_0 | V_DAC | V_3_3);
  P5REN = 0x00;
}

void Init_Port_6(void)
{
  P6OUT = 0x00;
  P6DIR = (LCD_BACKLITE | R_FORWARD | R_REVERSE | L_FORWARD | L_REVERSE | P6_5 | GRN_LED);
  P6SEL0 = 0x00;
  P6SEL1 = 0x00;
  P6REN = 0x00;
}
