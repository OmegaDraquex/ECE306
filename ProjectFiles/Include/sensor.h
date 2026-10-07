//==============================================================================
// File Name:    sensor.h
// Description:  Header file for Project 6 ADC subsystem, IR line sensors,
//               thumbwheel conversion, and emitter control.
//
// Author:       Anthony Bianchi
// Date:         October 2026
// Built with:   Code Composer Studio v12+
//==============================================================================

#ifndef SENSOR_H_
#define SENSOR_H_

#include "Include/macros.h"

//------------------------------------------------------------------------------
// Global BCD Digits (Carlson Project 6 Architecture)
//------------------------------------------------------------------------------
extern char thousands;
extern char hundreds;
extern char tens;
extern char ones;

//------------------------------------------------------------------------------
// Global ADC Conversion Results
//------------------------------------------------------------------------------
extern volatile unsigned int ADC_Thumb;
extern volatile unsigned int ADC_Left_Det;
extern volatile unsigned int ADC_Right_Det;
extern volatile unsigned char adc_char;
extern volatile unsigned char adc_data_ready;
extern unsigned char emitter_state;

//------------------------------------------------------------------------------
// Sensor & ADC Function Prototypes
//------------------------------------------------------------------------------
void Init_ADC(void);
void Start_ADC_Sequence(void);
void HEXtoBCD(int hex_value);
void Emitter_On(void);
void Emitter_Off(void);
void Emitter_Toggle(void);
unsigned char Evaluate_Line_Position(void);

#endif /* SENSOR_H_ */
