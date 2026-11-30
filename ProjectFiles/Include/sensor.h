//==============================================================================
// File Name: sensor.h
// Description: Header file for the ADC subsystem, IR line detectors, ambient/
//              white/black calibration engine, thumbwheel reading, and BCD
//              display conversion.
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#ifndef SENSOR_H_
#define SENSOR_H_

#include "Include/macros.h"

//------------------------------------------------------------------------------
// Global BCD Digits (Carlson HEXtoBCD Architecture)
//------------------------------------------------------------------------------
extern char thousands;
extern char hundreds;
extern char tens;
extern char ones;

//------------------------------------------------------------------------------
// Global ADC Conversion Results (10-bit Scaled: 0 to 1023)
//------------------------------------------------------------------------------
extern volatile unsigned int ADC_Thumb;
extern volatile unsigned int ADC_Left_Det;
extern volatile unsigned int ADC_Right_Det;
extern volatile unsigned char adc_char;
extern volatile unsigned char adc_data_ready;
extern unsigned char emitter_state;

//------------------------------------------------------------------------------
// Project 7 Calibration & Dynamic Threshold Globals
//------------------------------------------------------------------------------
extern unsigned char cal_step;
extern unsigned int cal_ambient_left;
extern unsigned int cal_ambient_right;
extern unsigned int cal_white_left;
extern unsigned int cal_white_right;
extern unsigned int cal_black_left;
extern unsigned int cal_black_right;

extern unsigned int thresh_black_left;
extern unsigned int thresh_black_right;
extern unsigned int thresh_gray_left;
extern unsigned int thresh_gray_right;

extern volatile unsigned int ADC_Bat;
extern volatile unsigned int bat_voltage_hundredths;
extern volatile unsigned int ir_cal_delay_ticks;
extern unsigned char ir_calibrated_flag;

#define IR_CAL_MAGIC_VALID          (0x5A3CU)
#define IR_CAL_DELAY_TICKS          (300U)  // 1.5s hand-clearance capture delay
#define IR_CAL_SETTLE_TICKS         (10U)   // 50ms photodiode/ADC settle (10x 5ms)
#define IR_REMOTE_CMD_NONE          (0U)
#define IR_REMOTE_CMD_AMBIENT       (1U)
#define IR_REMOTE_CMD_WHITE         (2U)
#define IR_REMOTE_CMD_BLACK         (3U)

typedef struct {
    unsigned int ambient_left;
    unsigned int ambient_right;
    unsigned int white_left;
    unsigned int white_right;
    unsigned int black_left;
    unsigned int black_right;
} IR_Calibration_FRAM_t;

//------------------------------------------------------------------------------
// Sensor, Calibration & ADC Function Prototypes
//------------------------------------------------------------------------------
void Init_ADC(void);
void Start_ADC_Sequence(void);
void HEXtoBCD(int hex_value);
void Emitter_On(void);
void Emitter_Off(void);
void Emitter_Toggle(void);

void Init_Calibration(void);
void Save_IR_Calibration_To_FRAM(void);
void Load_IR_Calibration_From_FRAM(void);
void Advance_Calibration_Step(void);
void Request_IR_Calibration_Step_Delayed(void);
void Request_IR_Calibration_Remote(unsigned char cmd);
void Cancel_IR_Calibration_Delay(void);
void Run_IR_Cal_Tick(void);
void Compute_Calibration_Thresholds(void);
unsigned char Evaluate_Line_Position(void);

// Atomic Snapshot Accessors (Eliminates ISR preemption skew)
void Get_Line_Sensors_Atomic(unsigned int *left, unsigned int *right);
unsigned int Get_Battery_Voltage_Atomic(void);

#endif /* SENSOR_H_ */
