//==============================================================================
// File Name: clocks.c
// Description: Clock system configuration for the MSP430FR2355.
//              Configures ACLK = 32.768 kHz (XT1 crystal),
//              MCLK = 8.0 MHz (DCO FLL), and SMCLK = 8.0 MHz.
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "Include/functions.h"
#include "msp430.h"
#include "Include/macros.h"

//------------------------------------------------------------------------------
// Function: Init_Clocks
// Description: Configures the MSP430FR2355 Clock System (CS) to provide:
//              - ACLK  = 32.768 kHz from external low-frequency crystal (XT1)
//              - MCLK  = 8.0 MHz from Frequency Locked Loop (FLL)
//              - SMCLK = 8.0 MHz derived from MCLK for timers and peripherals
// Inputs: None
// Outputs: None
// Globals: WDTCTL, CSCTL1, CSCTL2, CSCTL3, CSCTL4, CSCTL5, CSCTL7, SFRIFG1, PM5CTL0
//------------------------------------------------------------------------------
void Init_Clocks(void)
{
    // Halt Watchdog Timer during clock initialization
    WDTCTL = WDTPW | WDTHOLD;

    // Clear oscillator fault flags until crystal and DCO stabilize
    do {
        CSCTL7 &= ~XT1OFFG; // Clear XT1 oscillator fault flag
        CSCTL7 &= ~DCOFFG;  // Clear DCO oscillator fault flag
        SFRIFG1 &= ~OFIFG;  // Clear system oscillator fault flag
    } while (SFRIFG1 & OFIFG);

    // Disable Frequency Locked Loop (FLL) while reconfiguring registers
    __bis_SR_register(SCG0);

    // CSCTL1: Enable DCO frequency trim and select 8MHz frequency range (DCORSEL_3)
    CSCTL1 = DCOFTRIMEN_1 | DCOFTRIM0 | DCOFTRIM1 | DCORSEL_3;

    // CSCTL2: Multiplier for 8MHz from 32.768kHz reference: (243 + 1) * 32768 = 7.995 MHz
    CSCTL2 = FLLD_0 + FLL_FLLN_8MHZ;

    // CSCTL3: Set external XT1 32.768 kHz crystal as FLL reference clock
    CSCTL3 |= SELREF__XT1CLK;

    // Allow clock system settling time
    __delay_cycles(FLL_LOOP_DELAY);

    // Re-enable FLL and run dynamic software trim algorithm
    __bic_SR_register(SCG0);
    Software_Trim();

    // CSCTL4: SELA = XT1CLK (32.768 kHz), SELMS = DCOCLKDIV (8 MHz)
    CSCTL4 = SELA__XT1CLK | SELMS__DCOCLKDIV;

    // CSCTL5: MCLK divider = 1 (8 MHz), SMCLK divider = 1 (8 MHz)
    CSCTL5 |= DIVM__1 | DIVS__1;

    // Unlock GPIO power configuration
    PM5CTL0 &= ~LOCKLPM5;
}

//------------------------------------------------------------------------------
// Function: Software_Trim
// Description: Optimizes the DCO tap setting to minimize frequency error
//              relative to the target 8 MHz operating point.
// Inputs: None
// Outputs: None
// Globals: CSCTL0, CSCTL1, CSCTL7
//------------------------------------------------------------------------------
void Software_Trim(void)
{
    unsigned int oldDcoTap = DCO_MAX_DELTA_INIT;
    unsigned int newDcoTap = DCO_MAX_DELTA_INIT;
    unsigned int newDcoDelta = DCO_MAX_DELTA_INIT;
    unsigned int bestDcoDelta = DCO_MAX_DELTA_INIT;
    unsigned int csCtl0Copy = CLEAR_REGISTER;
    unsigned int csCtl1Copy = CLEAR_REGISTER;
    unsigned int csCtl0Read = CLEAR_REGISTER;
    unsigned int csCtl1Read = CLEAR_REGISTER;
    unsigned int dcoFreqTrim = DCO_FREQ_TRIM_DEFAULT;
    unsigned char endLoop = FALSE;

    do {
        CSCTL0 = DCO_TAP_DEFAULT; // Set starting DCO tap to midpoint (256)
        do {
            CSCTL7 &= ~DCOFFG;    // Clear DCO fault flag
        } while (CSCTL7 & DCOFFG);

        __delay_cycles((unsigned int)FLL_SETTLE_CYCLES * MCLK_FREQ_MHZ);
        while ((CSCTL7 & (FLLUNLOCK0 | FLLUNLOCK1)) && ((CSCTL7 & DCOFFG) == CLEAR_REGISTER));

        csCtl0Read = CSCTL0;
        csCtl1Read = CSCTL1;
        oldDcoTap = newDcoTap;
        newDcoTap = csCtl0Read & DCO_TAP_MASK;
        dcoFreqTrim = (csCtl1Read & DCO_TRIM_MASK) >> DCO_TRIM_SHIFT;

        if (newDcoTap < DCO_TAP_MIDPOINT)
        {
            newDcoDelta = DCO_TAP_MIDPOINT - newDcoTap;
            if ((oldDcoTap != DCO_MAX_DELTA_INIT) && (oldDcoTap >= DCO_TAP_MIDPOINT))
            {
                endLoop = TRUE;
            }
            else
            {
                dcoFreqTrim--;
                CSCTL1 = (csCtl1Read & (~DCOFTRIM)) | (dcoFreqTrim << DCO_TRIM_SHIFT);
            }
        }
        else
        {
            newDcoDelta = newDcoTap - DCO_TAP_MIDPOINT;
            if (oldDcoTap < DCO_TAP_MIDPOINT)
            {
                endLoop = TRUE;
            }
            else
            {
                dcoFreqTrim++;
                CSCTL1 = (csCtl1Read & (~DCOFTRIM)) | (dcoFreqTrim << DCO_TRIM_SHIFT);
            }
        }

        if (newDcoDelta < bestDcoDelta)
        {
            csCtl0Copy = csCtl0Read;
            csCtl1Copy = csCtl1Read;
            bestDcoDelta = newDcoDelta;
        }
    } while (endLoop == FALSE);

    // Apply the best identified calibration tap and trim settings
    CSCTL0 = csCtl0Copy;
    CSCTL1 = csCtl1Copy;
    while (CSCTL7 & (FLLUNLOCK0 | FLLUNLOCK1));
}
