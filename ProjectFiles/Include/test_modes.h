//==============================================================================
// File Name: test_modes.h
// Description: Function prototypes and state enumerations for the Project 8
//              Thumbwheel-selectable test modes:
//              Mode 1: IMU-Aided Smooth Circle & Lap Direction Tracking
//              Mode 2: Straight-Line Multi-Speed Calibrator
//              Mode 3: Min/Max Speed & Motor Voltage Macro Calibrator (Safe Bench)
//              Mode 4: Original Project 7 IR Circle Navigation Run
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#ifndef TEST_MODES_H_
#define TEST_MODES_H_

#include "msp430.h"

// Thumbwheel Mode Selection Enums
#define TEST_MODE_CIRCLE_IMU        (1) // Mode 1: IMU Smooth Circle & Laps
#define TEST_MODE_STRAIGHT_CALIB    (2) // Mode 2: Multi-Speed Straight Calibrator
#define TEST_MODE_VOLTAGE_CALIB     (3) // Mode 3: Min/Max Voltage Macro Calibrator
#define TEST_MODE_PROJ7_ORIGINAL    (4) // Mode 4: Original Project 7 IR Circle Run

// Thumbwheel ADC threshold boundaries (0..1023 divided into 4 quarters)
#define THUMB_MODE_1_MAX            (255)
#define THUMB_MODE_2_MAX            (511)
#define THUMB_MODE_3_MAX            (767)

// Straight Calibration Sub-Speeds
#define STRAIGHT_SPEED_LOW          (1)
#define STRAIGHT_SPEED_MED          (2)
#define STRAIGHT_SPEED_HIGH         (3)

// Mode 3 Safe Voltage Calibrator States
#define VOLT_CAL_PROMPT_DISCONNECT  (0)
#define VOLT_CAL_MEASURING_MIN      (1)
#define VOLT_CAL_MEASURING_MAX      (2)
#define VOLT_CAL_REPORT_MACROS      (3)

// Function prototypes
unsigned char Get_Selected_Test_Mode(void);
void Start_Selected_Test_Mode(void);
void Run_Selected_Test_Mode(void);
void Stop_Active_Test_Mode(void);

void Start_Test_Mode_1_IMU_Circle(void);
void Run_Test_Mode_1_IMU_Circle(void);

void Start_Test_Mode_2_Straight(void);
void Run_Test_Mode_2_Straight(void);

void Start_Test_Mode_3_Voltage(void);
void Run_Test_Mode_3_Voltage(void);

void Test_Modes_Process_Display(void);

extern unsigned char current_test_mode;
extern unsigned char test_mode_running;
extern unsigned int straight_calib_speed_idx;
extern unsigned int volt_cal_state;
extern unsigned int reported_min_dac_macro;
extern unsigned int reported_max_dac_macro;

#endif /* TEST_MODES_H_ */
