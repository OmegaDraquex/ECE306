//==============================================================================
// File Name: msp430.h (Desktop Mock for Unit Testing)
// Description: Lightweight hardware mock definitions, SFR registers, and
//              compiler intrinsic stubs allowing bare-metal MSP430FR2355
//              code to compile and run unit tests on host platforms (GCC/Clang).
//==============================================================================

#ifndef MOCK_MSP430_H_
#define MOCK_MSP430_H_

#ifdef __GNUC__
#pragma GCC diagnostic ignored "-Wunknown-pragmas"
#endif

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

//------------------------------------------------------------------------------
// Intrinsic Functions & Compiler Helpers
//------------------------------------------------------------------------------
#define __interrupt
#define __even_in_range(x, y) (x)
#define __delay_cycles(n)     ((void)0)

// Status Register Bits
#define GIE                   (0x0008)
extern uint16_t mock_SR_register;
#define __get_SR_register()   (mock_SR_register)
#define __bis_SR_register(x)  (mock_SR_register |= (x))
#define __bic_SR_register(x)  (mock_SR_register &= ~(x))
#define _enable_interrupts()  (mock_SR_register |= GIE)
#define _disable_interrupts() (mock_SR_register &= ~GIE)

//------------------------------------------------------------------------------
// Special Function Registers (SFRs) - Digital I/O Ports
//------------------------------------------------------------------------------
extern uint8_t P1IN, P1OUT, P1DIR, P1REN, P1SEL0, P1SEL1, P1SELC, P1IES, P1IFG, P1IE;
extern uint8_t P2IN, P2OUT, P2DIR, P2REN, P2SEL0, P2SEL1, P2SELC, P2IES, P2IFG, P2IE;
extern uint8_t P3IN, P3OUT, P3DIR, P3REN, P3SEL0, P3SEL1, P3SELC, P3IES, P3IFG, P3IE;
extern uint8_t P4IN, P4OUT, P4DIR, P4REN, P4SEL0, P4SEL1, P4SELC, P4IES, P4IFG, P4IE;
extern uint8_t P5IN, P5OUT, P5DIR, P5REN, P5SEL0, P5SEL1, P5SELC, P5IES, P5IFG, P5IE;
extern uint8_t P6IN, P6OUT, P6DIR, P6REN, P6SEL0, P6SEL1, P6SELC, P6IES, P6IFG, P6IE;

extern uint16_t P2IV;
extern uint16_t P4IV;

#define P4IV_16               (16)
#define P4IV__P4IFG1          (0x04)
#define P2IV_16               (16)
#define P2IV__P2IFG3          (0x08)

//------------------------------------------------------------------------------
// Timer B0 & B3 Registers
//------------------------------------------------------------------------------
extern uint16_t TB0CTL, TB0EX0, TB0R, TB0CCR0, TB0CCTL0;
extern uint16_t TB0CCR1, TB0CCTL1, TB0CCR2, TB0CCTL2, TB0IV;
extern uint16_t TB3CTL, TB3EX0, TB3R, TB3CCR0;
extern uint16_t TB3CCTL1, TB3CCR1, TB3CCTL2, TB3CCR2;
extern uint16_t TB3CCTL3, TB3CCR3, TB3CCTL4, TB3CCR4, TB3CCTL5, TB3CCR5;

#define TBSSEL__SMCLK         (0x0200)
#define MC__CONTINOUS         (0x0020)
#define MC__UP                (0x0010)
#define ID__2                 (0x0040)
#define TBCLR                 (0x0004)
#define TBIE                  (0x0002)
#define TBIFG                 (0x0001)
#define CCIE                  (0x0010)
#define CCIFG                 (0x0001)
#define TBIDEX__8             (0x0007)
#define OUTMOD_7              (0x00E0)

#define TB0IV_NONE            (0x00)
#define TB0IV_TBCCR1          (0x02)
#define TB0IV_TBCCR2          (0x04)
#define TB0IV_TBIFG           (0x0E)

//------------------------------------------------------------------------------
// ADC12_B Registers
//------------------------------------------------------------------------------
extern uint16_t ADCCTL0, ADCCTL1, ADCCTL2, ADCMCTL0, ADCIFG, ADCIE, ADCMEM0, ADCIV;

#define ADCENC                (0x0002)
#define ADCSC                 (0x0001)
#define ADCBUSY               (0x0001)
#define ADCSHT_2              (0x0200)
#define ADCMSC                (0x0080)
#define ADCON                 (0x0010)
#define ADCSHS_0              (0x0000)
#define ADCSHP                (0x0200)
#define ADCISSH               (0x0100)
#define ADCDIV_0              (0x0000)
#define ADCSSEL_0             (0x0000)
#define ADCCONSEQ_0           (0x0000)
#define ADCPDIV0              (0x0000)
#define ADCRES_2              (0x0020)
#define ADCDF                 (0x0008)
#define ADCSR                 (0x0004)
#define ADCSREF_0             (0x0000)
#define ADCINCH_0             (0x0000)
#define ADCINCH_1             (0x0001)
#define ADCINCH_2             (0x0002)
#define ADCINCH_3             (0x0003)
#define ADCINCH_4             (0x0004)
#define ADCINCH_5             (0x0005)
#define ADCINCH_6             (0x0006)
#define ADCINCH_7             (0x0007)
#define ADCINCH_8             (0x0008)
#define ADCINCH_9             (0x0009)
#define ADCINCH_10            (0x000A)
#define ADCINCH_11            (0x000B)
#define ADCINCH_12            (0x000C)
#define ADCINCH_13            (0x000D)
#define ADCINCH_14            (0x000E)
#define ADCINCH_15            (0x000F)
#define ADCIE0                (0x0001)

#define ADCIV_NONE            (0x0000)
#define ADCIV_ADCOVIFG        (0x0002)
#define ADCIV_ADCTOVIFG       (0x0004)
#define ADCIV_ADCHIIFG        (0x0006)
#define ADCIV_ADCLOIFG        (0x0008)
#define ADCIV_ADCINIFG        (0x000A)
#define ADCIV_ADCIFG          (0x000C)

//------------------------------------------------------------------------------
// SAC-L3 (Smart Analog Combo) Registers
//------------------------------------------------------------------------------
extern uint16_t SAC3DAT, SAC3DAC, SAC3OA, SAC3PGA;

#define DACSREF_0             (0x0000)
#define DACLSEL_0             (0x0000)
#define NMUXEN                (0x0020)
#define PMUXEN                (0x0010)
#define PSEL_1                (0x0004)
#define NSEL_1                (0x0001)
#define OAPM                  (0x0400)
#define MSEL_1                (0x0001)
#define SACEN                 (0x0001)
#define OAEN                  (0x0002)
#define DACEN                 (0x0001)

//------------------------------------------------------------------------------
// eUSCI_A0 and eUSCI_A1 (UART) Registers
//------------------------------------------------------------------------------
extern uint16_t UCA0CTLW0, UCA0BRW, UCA0MCTLW, UCA0STATW, UCA0RXBUF, UCA0TXBUF, UCA0IE, UCA0IFG, UCA0IV;
extern uint16_t UCA1CTLW0, UCA1BRW, UCA1MCTLW, UCA1STATW, UCA1RXBUF, UCA1TXBUF, UCA1IE, UCA1IFG, UCA1IV;

#define UCSWRST               (0x0001)
#define UCSSEL__SMCLK         (0x0080)
#define UCOS16                (0x0001)
#define UCRXIE                (0x0001)
#define UCTXIE                (0x0002)
#define UCRXIFG               (0x0001)
#define UCTXIFG               (0x0002)

#define EUSCI_A0_VECTOR       (33)
#define EUSCI_A1_VECTOR       (32)

//------------------------------------------------------------------------------
// Watchdog & Power Management
//------------------------------------------------------------------------------
extern uint16_t WDTCTL;
extern uint16_t PM5CTL0;
extern uint16_t CSCTL7;
extern uint16_t SFRIFG1;

#define WDTPW                 (0x5A00)
#define WDTHOLD               (0x0080)
#define LOCKLPM5              (0x0001)
#define OFIFG                 (0x0002)
#define DCOFFG                (0x0001)
#define FLLUNLOCK0            (0x0100)
#define FLLUNLOCK1            (0x0200)

// Helper function to reset all mock SFR registers to power-on states
void Mock_Reset_All_Registers(void);

#ifdef __cplusplus
}
#endif

#endif /* MOCK_MSP430_H_ */
