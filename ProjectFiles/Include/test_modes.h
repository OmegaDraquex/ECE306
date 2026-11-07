//==============================================================================
// File Name: test_modes.h
// Description: Function prototypes and state enumerations for the 7-mode
//              Thumbwheel-selectable menu layout:
//              Mode 0 (TEST_MODE_PROJECT_9): Project 9 ESP32-WROOM IoT Mode
//              Mode 1 (TEST_MODE_HW_9):      Homework 9 Scrolling Menus (menus.c)
//              Mode 2 (TEST_MODE_I2C_SCAN):  Live I2C Bus & Pin Scanner
//              Mode 3 (TEST_MODE_IMU_DIAG):  Self-Healing BNO055 IMU Diagnostics
//              Mode 4 (TEST_MODE_TOF_DIAG):  Self-Healing VL53L0X ToF Diagnostics
//              Mode 5 (TEST_MODE_FLOW_DIAG): Self-Healing PMW3901 Flow Diagnostics
//              Mode 6 (TEST_MODE_CAL):       Master Autonomous Calibration Launcher
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#ifndef TEST_MODES_H_
#define TEST_MODES_H_

#include "msp430.h"

//------------------------------------------------------------------------------
// 10-Mode Thumbwheel Selection Enumerations
//------------------------------------------------------------------------------
#define TEST_MODE_PROJECT_9         (0) // Mode 0: Project 9 ESP32-WROOM IoT Mode
#define TEST_MODE_TOF_DIAG          (1) // Mode 1: VL53L0X Time-of-Flight Live Diagnostics
#define TEST_MODE_IMU_DIAG          (2) // Mode 2: BNO055 9-DOF IMU Live Diagnostics
#define TEST_MODE_FLOW_DIAG         (3) // Mode 3: PMW3901 Flow Diagnostics & 15cm Shuttle Demo
#define TEST_MODE_IR_CAL            (4) // Mode 4: Multi-Stage IR Sensor Line Calibration
#define TEST_MODE_MOTOR_SUITE       (5) // Mode 5: 3-Speed Motor Trim Suite (Fast, Med, Slow)
#define TEST_MODE_TURN_CAL          (6) // Mode 6: Floor-Adaptive 90/180 Precision Turn Calibration
#define TEST_MODE_SLALOM            (7) // Mode 7: Precision Slalom & Multi-Sensor Autonomous Navigator
#define TEST_MODE_SYS_STATUS        (8) // Mode 8: System Status & Power Hub (Vbat, IP, Sensor Health)
#define TEST_MODE_ROOMBA_MAP        (9) // Mode 9: 15-Second Roomba & Real-Time 10 Hz Wi-Fi Vector Map

// Thumbwheel ADC threshold boundaries (0..1023 divided into 10 equal bands ~102 counts)
#define THUMB_MODE_0_MAX            (102) // 0..102   -> Mode 0: Wi-Fi / IoT
#define THUMB_MODE_1_MAX            (204) // 103..204 -> Mode 1: VL53L0X ToF
#define THUMB_MODE_2_MAX            (306) // 205..306 -> Mode 2: BNO055 9-DOF IMU
#define THUMB_MODE_3_MAX            (408) // 307..408 -> Mode 3: Flow + 15cm Shuttle
#define THUMB_MODE_4_MAX            (510) // 409..510 -> Mode 4: IR Line Calibration
#define THUMB_MODE_5_MAX            (612) // 511..612 -> Mode 5: 3-Speed Motor Suite
#define THUMB_MODE_6_MAX            (714) // 613..714 -> Mode 6: Floor-Adaptive Turn Calib
#define THUMB_MODE_7_MAX            (816) // 715..816 -> Mode 7: Precision Slalom Navigator
#define THUMB_MODE_8_MAX            (918) // 817..918 -> Mode 8: System Status & Battery
                                          // 919..1023 -> Mode 9: 15s Roomba Wi-Fi Vector Map

// Diagnostic Polling Intervals (in 5ms TB0CCR0 ticks)
#define DIAG_FAST_POLL_TICKS        (20)  // 20 * 5ms = 100ms (10 Hz IMU / Flow poll - prevents BNO055 M0 overload)
#define DIAG_TOF_POLL_TICKS         (20)  // 20 * 5ms = 100ms (10 Hz ToF poll)
#define DIAG_REPROBE_TICKS          (40)  // 40 * 5ms = 200ms auto-reconnect probe
#define DIAG_SCAN_POLL_TICKS        (60)  // 60 * 5ms = 300ms I2C bus sweep interval

#define I2C_SCAN_MAX_FOUND          (3)   // Up to 3 hex addresses displayed on Line 3

//------------------------------------------------------------------------------
// Public State Variables
//------------------------------------------------------------------------------
extern unsigned char current_test_mode;
extern unsigned char test_mode_running;
extern unsigned char i2c_scan_found_count;
extern unsigned char i2c_scan_addrs[I2C_SCAN_MAX_FOUND];
extern unsigned char i2c_sda_pin_high;
extern unsigned char i2c_scl_pin_high;

//------------------------------------------------------------------------------
// Function Prototypes
//------------------------------------------------------------------------------
unsigned char Get_Selected_Test_Mode(void);
void Start_Selected_Test_Mode(void);
void Run_Selected_Test_Mode(void);
void Stop_Active_Test_Mode(void);

void Start_Test_Mode_I2C_Scan(void);
void Run_Test_Mode_I2C_Scan(void);

void Start_Test_Mode_0_Diag(void);
void Run_Test_Mode_0_Diag(void);

void Start_Test_Mode_7_TOF(void);
void Run_Test_Mode_7_TOF(void);

void Start_Test_Mode_8_Flow(void);
void Run_Test_Mode_8_Flow(void);

void Start_Test_Mode_Cal(void);
void Run_Test_Mode_Cal(void);

void Test_Modes_Process_Display(void);

#endif /* TEST_MODES_H_ */
