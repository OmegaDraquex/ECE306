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
// 8-Mode Thumbwheel Selection Enumerations
//------------------------------------------------------------------------------
#define TEST_MODE_PROJECT_9         (0) // Mode 0: Project 9 ESP32-WROOM IoT Mode
#define TEST_MODE_HW_9              (1) // Mode 1: Homework 9 Scrolling Menus
#define TEST_MODE_I2C_SCAN          (2) // Mode 2: Live I2C Bus & Pin Health Scanner
#define TEST_MODE_IMU_DIAG          (3) // Mode 3: BNO055 9-DOF IMU Live Diagnostics
#define TEST_MODE_TOF_DIAG          (4) // Mode 4: VL53L0X Time-of-Flight Live Diagnostics
#define TEST_MODE_FLOW_DIAG         (5) // Mode 5: PMW3901 / XIAO Optical Flow Live Diagnostics
#define TEST_MODE_CAL               (6) // Mode 6: Master Autonomous Calibration Launcher
#define TEST_MODE_SHAPES            (7) // Mode 7: Closed-Loop Shapes (Square & Circle)

// Thumbwheel ADC threshold boundaries (0..1023 divided into 8 equal bands ~128 counts)
#define THUMB_MODE_0_MAX            (127) // 0..127   -> Mode 0: Project 9 IoT
#define THUMB_MODE_1_MAX            (255) // 128..255 -> Mode 1: Homework 9 Menus
#define THUMB_MODE_2_MAX            (383) // 256..383 -> Mode 2: I2C Bus Scanner
#define THUMB_MODE_3_MAX            (511) // 384..511 -> Mode 3: BNO055 IMU Diag
#define THUMB_MODE_4_MAX            (639) // 512..639 -> Mode 4: VL53L0X ToF Diag
#define THUMB_MODE_5_MAX            (767) // 640..767 -> Mode 5: Optical Flow Diag
#define THUMB_MODE_6_MAX            (895) // 768..895 -> Mode 6: CAL Launcher
                                          // 896..1023 -> Mode 7: Shapes Launcher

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
