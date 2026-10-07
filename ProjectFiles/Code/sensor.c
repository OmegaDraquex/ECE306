//==============================================================================
// File Name:    sensor.c
// Description:  Analog-to-Digital Converter (ADC) configuration, interrupt
//               sequencer, IR line detector processing, thumbwheel reading,
//               and BCD display conversion.
//
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/sensor.h"

//------------------------------------------------------------------------------
// Global BCD Character Storage (Required by Carlson Project 6)
//------------------------------------------------------------------------------
char thousands = '0';
char hundreds  = '0';
char tens      = '0';
char ones      = '0';

//------------------------------------------------------------------------------
// ADC Conversion Results and Sequencing Flags
//------------------------------------------------------------------------------
volatile unsigned int ADC_Thumb     = 0;  // Channel A5 (P1.5)
volatile unsigned int ADC_Left_Det  = 0;  // Channel A2 (P1.2)
volatile unsigned int ADC_Right_Det = 0;  // Channel A3 (P1.3)

volatile unsigned char adc_char       = ADC_CHANNEL_THUMB;
volatile unsigned char adc_data_ready = FALSE;

// IR Emitter State (Defaults to OFF on startup, enabled during active tasks)
unsigned char emitter_state = EMITTER_OFF;

//------------------------------------------------------------------------------
// Function: Init_ADC
// Description: Configures the 10-bit Analog-to-Digital Converter (ADC) to
//              sample the Thumbwheel (A5), Left Detector (A2), and Right
//              Detector (A3). Sourced by SMCLK (8MHz) with interrupt-driven
//              channel switching.
//------------------------------------------------------------------------------
void Init_ADC(void)
{
    // Ensure conversion is disabled before altering settings
    ADCCTL0 &= ~ADCENC;

    // ADCCTL0:
    // - ADCSHT_2: 16 ADC clock cycles sample-and-hold duration
    // - ADCON: Turn on the ADC core
    ADCCTL0 = ADCSHT_2 | ADCON;

    // ADCCTL1:
    // - ADCSSEL_2: Clock sourced from SMCLK (8 MHz)
    // - ADCSHP: Sample-and-hold signal sourced from internal sampling timer
    // - ADCCONSEQ_0: Single-channel, single-conversion mode
    ADCCTL1 = ADCSSEL_2 | ADCSHP;

    // ADCCTL2:
    // - ADCRES_1: 10-bit resolution (values from 0x0000 to 0x03FF / 0 to 1023)
    ADCCTL2 = ADCRES_1;

    // ADCMCTL0:
    // - ADCSREF_0: Reference voltages VR+ = AVCC, VR- = AVSS
    // - ADCINCH_5: Initial channel set to A5 (Thumbwheel)
    ADCMCTL0 = ADCINCH_5;

    // Enable ADC conversion complete interrupt
    ADCIE |= ADCIE0;

    // Clear interrupt flags
    ADCIFG = CLEAR_REGISTER;
}

//------------------------------------------------------------------------------
// Function: Start_ADC_Sequence
// Description: Initiates a non-blocking 3-channel ADC sweep starting with
//              the Thumbwheel (A5), followed by Left Det (A2) and Right Det (A3)
//              via the ADC interrupt service routine.
//------------------------------------------------------------------------------
void Start_ADC_Sequence(void)
{
    // Start sequence only if ADC is not currently converting
    if (!(ADCCTL1 & ADCBUSY))
    {
        adc_char = ADC_CHANNEL_THUMB;
        ADCCTL0 &= ~ADCENC;
        ADCMCTL0 = ADCINCH_5;
        ADCCTL0 |= ADCENC | ADCSC;
    }
}

//------------------------------------------------------------------------------
// Function: ADC_ISR
// Description: Interrupt Service Routine for the ADC. Implements Carlson's
//              recommended jump-table case statement using ADCIV to rapidly
//              service conversions and cycle through analog channels.
//------------------------------------------------------------------------------
#pragma vector = ADC_VECTOR
__interrupt void ADC_ISR(void)
{
    switch (__even_in_range(ADCIV, ADCIV_ADCIFG))
    {
    case ADCIV_NONE:
        break;

    case ADCIV_ADCOVIFG:    // ADC memory overflow
        break;

    case ADCIV_ADCTOVIFG:   // ADC conversion time overflow
        break;

    case ADCIV_ADCHIIFG:    // Window comparator high limit
        break;

    case ADCIV_ADCLOIFG:    // Window comparator low limit
        break;

    case ADCIV_ADCINIFG:    // Window comparator in-range
        break;

    case ADCIV_ADCIFG:      // ADCMEM0 conversion result ready
        switch (adc_char)
        {
        case ADC_CHANNEL_THUMB:
            ADC_Thumb = ADCMEM0;
            adc_char = ADC_CHANNEL_LEFT;

            // Switch to Left IR Detector (Channel A2, P1.2)
            ADCCTL0 &= ~ADCENC;
            ADCMCTL0 = ADCINCH_2;
            ADCCTL0 |= ADCENC | ADCSC;
            break;

        case ADC_CHANNEL_LEFT:
            ADC_Left_Det = ADCMEM0;
            adc_char = ADC_CHANNEL_RIGHT;

            // Switch to Right IR Detector (Channel A3, P1.3)
            ADCCTL0 &= ~ADCENC;
            ADCMCTL0 = ADCINCH_3;
            ADCCTL0 |= ADCENC | ADCSC;
            break;

        case ADC_CHANNEL_RIGHT:
            ADC_Right_Det = ADCMEM0;
            adc_char = ADC_CHANNEL_THUMB;
            adc_data_ready = TRUE;
            ADCCTL0 &= ~ADCENC;
            break;

        default:
            adc_char = ADC_CHANNEL_THUMB;
            break;
        }
        break;

    default:
        break;
    }
}

//------------------------------------------------------------------------------
// Function: HEXtoBCD
// Description: Converts a 10-bit binary ADC value (0-1023) into 4 decimal
//              ASCII characters (thousands, hundreds, tens, ones) using
//              repeated subtraction loops, avoiding division and modulo.
//------------------------------------------------------------------------------
void HEXtoBCD(int hex_value)
{
    thousands = RESET_STATE;
    while (hex_value >= BCD_THOUSANDS_WEIGHT)
    {
        hex_value -= BCD_THOUSANDS_WEIGHT;
        thousands++;
    }

    hundreds = RESET_STATE;
    while (hex_value >= BCD_HUNDREDS_WEIGHT)
    {
        hex_value -= BCD_HUNDREDS_WEIGHT;
        hundreds++;
    }

    tens = RESET_STATE;
    while (hex_value >= BCD_TENS_WEIGHT)
    {
        hex_value -= BCD_TENS_WEIGHT;
        tens++;
    }

    ones = RESET_STATE;
    while (hex_value >= BCD_ONES_WEIGHT)
    {
        hex_value -= BCD_ONES_WEIGHT;
        ones++;
    }

    // Convert decimal numbers to ASCII characters by ORing with 0x30 ('0')
    thousands |= ASCII_CHAR_OFFSET;
    hundreds  |= ASCII_CHAR_OFFSET;
    tens      |= ASCII_CHAR_OFFSET;
    ones      |= ASCII_CHAR_OFFSET;
}

//------------------------------------------------------------------------------
// IR Emitter Control Functions
//------------------------------------------------------------------------------
void Emitter_On(void)
{
    P2OUT |= IR_LED;
    emitter_state = EMITTER_ON;
}

void Emitter_Off(void)
{
    P2OUT &= ~IR_LED;
    emitter_state = EMITTER_OFF;
}

void Emitter_Toggle(void)
{
    if (emitter_state == EMITTER_ON)
    {
        Emitter_Off();
    }
    else
    {
        Emitter_On();
    }
}

//------------------------------------------------------------------------------
// Function: Evaluate_Line_Position
// Description: Compares current left and right detector readings against
//              the black line threshold to identify the surface state.
// Returns: LINE_NONE, LINE_LEFT, LINE_RIGHT, or LINE_CENTER
//------------------------------------------------------------------------------
unsigned char Evaluate_Line_Position(void)
{
    unsigned char left_detected  = (ADC_Left_Det >= BLACK_LINE_THRESHOLD);
    unsigned char right_detected = (ADC_Right_Det >= BLACK_LINE_THRESHOLD);

    if (left_detected && right_detected)
    {
        return LINE_CENTER;
    }
    else if (left_detected)
    {
        return LINE_LEFT;
    }
    else if (right_detected)
    {
        return LINE_RIGHT;
    }
    else
    {
        return LINE_NONE;
    }
}
