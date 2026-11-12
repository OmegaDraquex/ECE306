//==============================================================================
// File Name: vl53l0x.h
// Description: Compact Time-of-Flight (ToF) laser rangefinder driver for the
//              STMicroelectronics VL53L0X sensor on the shared I2C bus:
//              - P2.0: SDA
//              - P3.4: SCL
//              Features stop_variable preservation, disconnect detection, and
//              automatic I2C bus recovery.
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#ifndef VL53L0X_H_
#define VL53L0X_H_

#include "msp430.h"

// Standard 7-bit I2C Address for VL53L0X out of reset
#define VL53L0X_I2C_ADDR             (0x29)

// VL53L0X Core Register Map
#define VL53L0X_REG_IDENTIFICATION_MODEL_ID      (0xC0)
#define VL53L0X_REG_VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV (0x89)
#define VL53L0X_REG_MSRC_CONFIG_CONTROL          (0x60)
#define VL53L0X_REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT (0x44)
#define VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG       (0x01)
#define VL53L0X_REG_DYNAMIC_SPAD_REF_EN_START_OFFSET (0x4F)
#define VL53L0X_REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD (0x4E)
#define VL53L0X_REG_GLOBAL_CONFIG_REF_EN_START_SELECT (0xB6)
#define VL53L0X_REG_SYSTEM_INTERRUPT_CONFIG_GPIO (0x0A)
#define VL53L0X_REG_GPIO_HV_MUX_ACTIVE_HIGH      (0x84)
#define VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR       (0x0B)
#define VL53L0X_REG_RESULT_INTERRUPT_STATUS      (0x13)
#define VL53L0X_REG_RESULT_RANGE_STATUS          (0x14)
#define VL53L0X_REG_SYS_RANGE_START              (0x00)

// Model ID expected value
#define VL53L0X_EXPECTED_DEVICE_ID               (0xEE)

// Range status codes
#define VL53L0X_RANGE_VALID                      (0)
#define VL53L0X_RANGE_SIGMA_FAIL                 (1)
#define VL53L0X_RANGE_SIGNAL_FAIL                (2)
#define VL53L0X_RANGE_OUT_OF_BOUNDS              (3)
#define VL53L0X_RANGE_HARDWARE_FAIL              (4)

// Driver interface functions
unsigned char Init_VL53L0X(void);
unsigned char VL53L0X_Is_Connected(void);
unsigned char VL53L0X_Start_Range_Async(void);
unsigned int VL53L0X_Poll_Distance_mm(unsigned char *new_sample);
unsigned int VL53L0X_Read_Distance_mm(void);
unsigned char VL53L0X_Write_Register(unsigned char reg, unsigned char val);
unsigned char VL53L0X_Read_Register(unsigned char reg, unsigned char *val);
unsigned char VL53L0X_Read_Multi(unsigned char reg, unsigned char *buf, unsigned char count);

// Public state variables
extern unsigned char vl53l0x_present;
extern unsigned char vl53l0x_model_id;
extern unsigned int vl53l0x_last_distance_mm;
extern unsigned char vl53l0x_range_status;
extern unsigned char vl53l0x_range_pending;

#endif /* VL53L0X_H_ */
