//==============================================================================
// File Name: dac.c
// Description: Configures Smart Analog Combo 3 (SAC-L3) in 12-bit DAC Buffer
//              Mode to regulate the LT1935 motor power supply board.
//              - Starts at DAC_INIT_VALUE (2725, ~2.0V minimum output)
//              - Gates DAC_ENB (P2.5) on battery voltage presence so USB-only
//                flashing never triggers LT1935 boost inrush current
//              - Supports instant one-step voltage reduction (fast -> slow)
//                and Timer B0 overflow-ramped voltage increase (slow -> fast)
//                per Professor Carlson's DAC lecture specifications.
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"

// Global DAC data register shadow and active target
volatile unsigned int DAC_data   = DAC_INIT_VALUE;
volatile unsigned int DAC_target = DAC_CRUISE_VALUE;
extern volatile unsigned char dac_overflow_count;

//------------------------------------------------------------------------------
// Function: Init_DAC
// Description: Configures SAC3 in DAC buffer mode:
//              - Reference voltage: AVCC (DACSREF_0)
//              - Latch trigger: Immediate load when SAC3DAT is written (DACLSEL_0)
//              - Op-Amp configured as unity-gain buffer (MSEL_1) on P3.5 (OA3O)
//              - Initial value set to DAC_INIT_VALUE (2725, ~2.0V) prior to
//                enabling DAC_ENB (P2.5) in Timer0_B1_ISR once V_BAT is live.
// Inputs: None
// Outputs: None
// Globals: DAC_data, DAC_target, SAC3DAT, SAC3DAC, SAC3OA, SAC3PGA,
//          P3OUT, P3DIR, P3SELC
//------------------------------------------------------------------------------
void Init_DAC(void)
{
    // Start at high DAC count -> lowest LT1935 output voltage (~2.0V)
    DAC_data   = DAC_INIT_VALUE;
    DAC_target = DAC_CRUISE_VALUE;
    SAC3DAT    = DAC_data;

    // Select AVCC as DAC reference; load DAC latch immediately on SAC3DAT write
    SAC3DAC  = DACSREF_0;
    SAC3DAC |= DACLSEL_0;

    // Configure SAC3 Op-Amp MUX and select 12-bit DAC as positive input
    SAC3OA   = NMUXEN;
    SAC3OA  |= PMUXEN;
    SAC3OA  |= PSEL_1;
    SAC3OA  |= NSEL_1;
    SAC3OA  |= OAPM;

    // Set Op-Amp as unity-gain buffer to improve DAC drive strength
    SAC3PGA  = MSEL_1;

    // Enable Smart Analog Combo and Operational Amplifier
    SAC3OA  |= SACEN;
    SAC3OA  |= OAEN;

    // Configure P3.5 (DAC_CNTL / OA3O) for analog ternary function
    P3OUT   &= ~DAC_CNTL;
    P3DIR   &= ~DAC_CNTL;
    P3SELC  |= DAC_CNTL;

    // Enable the 12-bit DAC core
    SAC3DAC |= DACEN;
}

//------------------------------------------------------------------------------
// Function: Set_DAC_Target
// Description: Dynamically adjusts the LT1935 motor rail voltage target:
//              - Fast -> Slow (target_dac >= DAC_data, lower motor voltage):
//                Applied in a single immediate step so the rail bleeds down
//                smoothly for pre-braking or low-speed turns.
//              - Slow -> Fast (target_dac < DAC_data, higher motor voltage):
//                Ramped gradually via the Timer B0 overflow interrupt (TBIE)
//                to prevent LT1935 boost inrush current from browning out VCC.
// Inputs: target_dac - Desired 12-bit SAC3 DAC count
// Outputs: None
// Globals: DAC_target, DAC_data, SAC3DAT, TB0CTL
//------------------------------------------------------------------------------
void Set_DAC_Target(unsigned int target_dac)
{
    if (target_dac < DAC_TARGET_6V)  target_dac = DAC_TARGET_6V;
    if (target_dac > DAC_INIT_VALUE) target_dac = DAC_INIT_VALUE;
    DAC_target = target_dac;

#ifdef HOST_TEST
    DAC_data = target_dac;
    SAC3DAT  = DAC_data;
    if (bat_voltage_hundredths >= BAT_MIN_ENABLE_HUNDREDTHS)
    {
        P2OUT |= DAC_ENB;
    }
#else
    if (target_dac >= DAC_data || (DAC_data - target_dac) <= 450U)
    {
        // Fast->Slow reduction or small step: apply immediately
        DAC_data = target_dac;
        SAC3DAT  = DAC_data;
    }
    else if (DAC_data > 2325U)
    {
        // Single pre-step below 2650 from brake/idle; Timer0_B0_ISR slews the rest every 5ms
        DAC_data = 2325U;
        SAC3DAT  = DAC_data;
    }

    // Only assert DAC_ENB after Timer B0 power-up overflow gating and live >=5.00V battery
    if (bat_voltage_hundredths >= BAT_MIN_ENABLE_HUNDREDTHS &&
        dac_overflow_count >= DAC_ENABLE_OVERFLOWS)
    {
        P2OUT |= DAC_ENB;
    }
#endif
}
