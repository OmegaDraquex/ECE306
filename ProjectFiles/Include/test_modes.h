//==============================================================================
// File Name: test_modes.h
// Description: Function prototypes and state enumerations for the consolidated
//              4-band Demo-Day Thumbwheel menu layout:
//              Band 0 (TEST_MODE_PROJECT_10):  Wi-Fi / RC / Project 10 Demo
//              Band 1 (TEST_MODE_SENSORS):     Read-Only IMU + ToF + Flow Diag
//              Band 2 (TEST_MODE_IR_CAL):      IR Line Sensor Calibration
//              Band 3 (TEST_MODE_MOTOR_SUITE): Vmin + 3-Speed Motor Trim Suite
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#ifndef TEST_MODES_H_
#define TEST_MODES_H_

#include "msp430.h"

//------------------------------------------------------------------------------
// 4-Mode Consolidated Thumbwheel Selection Enumerations
//------------------------------------------------------------------------------
#define TEST_MODE_PROJECT_9         (0U) // Band 0: Project 10 Demo (Wi-Fi/RC/BL)
#define TEST_MODE_PROJECT_10        TEST_MODE_PROJECT_9
#define TEST_MODE_SENSORS           (1U) // Band 1: Read-Only Combined Sensors
#define TEST_MODE_IR_CAL            (2U) // Band 2: IR Sensor Line Calibration
#define TEST_MODE_MOTOR_SUITE       (3U) // Band 3: 3-Speed Motor Trim Suite

// Thumbwheel ADC threshold boundaries (0..1023 divided into 4 equal 256 bands)
#define THUMB_MODE_0_MAX            (255U) //   0..255  -> Band 0: Project 10
#define THUMB_MODE_1_MAX            (511U) // 256..511  -> Band 1: Live Sensors
#define THUMB_MODE_2_MAX            (767U) // 512..767  -> Band 2: IR Line Calib
                                           // 768..1023 -> Band 3: Motor Suite

// Diagnostic Polling Intervals (in 5ms TB0CCR0 ticks)
#define DIAG_FAST_POLL_TICKS        (20U) // 20 * 5ms = 100ms (10 Hz sensor poll)
#define DIAG_TOF_POLL_TICKS         (20U) // 20 * 5ms = 100ms (10 Hz ToF poll)
#define DIAG_REPROBE_TICKS          (40U) // 40 * 5ms = 200ms auto-reconnect probe
#define BG_SENSOR_REPROBE_TICKS     (200U) // 1.0s background I2C reprobe period

//------------------------------------------------------------------------------
// Public State Variables
//------------------------------------------------------------------------------
extern unsigned char current_test_mode;
extern unsigned char test_mode_running;

//------------------------------------------------------------------------------
// Function Prototypes
//------------------------------------------------------------------------------
unsigned char Get_Selected_Test_Mode(void);
void Start_Selected_Test_Mode(void);
void Run_Selected_Test_Mode(void);
void Stop_Active_Test_Mode(void);

void Start_Test_Mode_Sensors(void);
void Run_Test_Mode_Sensors(void);

void Start_Test_Mode_Cal(void);
void Run_Test_Mode_Cal(void);

void Test_Modes_Process_Display(void);

#endif /* TEST_MODES_H_ */
