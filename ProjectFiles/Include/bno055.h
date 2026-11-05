//==============================================================================
// File Name: bno055.h
// Description: Header file for Adafruit 9-DOF BNO055 Intelligent 9-Axis
//              Absolute Orientation Sensor and shared bit-banged I2C bus
//              diagnostics on P2.0 (SDA) and P3.4 / J16 SMCLK pin (SCL).
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#ifndef BNO055_H_
#define BNO055_H_

#include "msp430.h"

//------------------------------------------------------------------------------
// BNO055 I2C Address Definitions
// Default Adafruit BNO055 address with ADR pin low (pull-down) is 0x28.
// If ADR pulled to 3.3V, address is 0x29.
//------------------------------------------------------------------------------
#define BNO055_I2C_ADDR_LO          (0x28)
#define BNO055_I2C_ADDR_HI          (0x29)
#define BNO055_I2C_ADDR             (BNO055_I2C_ADDR_LO)

// I2C Scanner 7-bit Address Bounds
#define I2C_SCAN_ADDR_MIN           (0x08)
#define I2C_SCAN_ADDR_MAX           (0x77)

// BNO055 Register Map (Page 0)
#define BNO055_CHIP_ID_ADDR         (0x00)
#define BNO055_ACC_ID_ADDR          (0x01)
#define BNO055_MAG_ID_ADDR          (0x02)
#define BNO055_GYR_ID_ADDR          (0x03)
#define BNO055_SW_REV_ID_LSB_ADDR   (0x04)
#define BNO055_SW_REV_ID_MSB_ADDR   (0x05)
#define BNO055_BL_REV_ID_ADDR       (0x06)
#define BNO055_PAGE_ID_ADDR         (0x07)

// Acceleration Data (Linear/Gravity combined)
#define BNO055_ACC_DATA_X_LSB_ADDR  (0x08)
#define BNO055_ACC_DATA_X_MSB_ADDR  (0x09)
#define BNO055_ACC_DATA_Y_LSB_ADDR  (0x0A)
#define BNO055_ACC_DATA_Y_MSB_ADDR  (0x0B)
#define BNO055_ACC_DATA_Z_LSB_ADDR  (0x0C)
#define BNO055_ACC_DATA_Z_MSB_ADDR  (0x0D)

// Magnetometer Data
#define BNO055_MAG_DATA_X_LSB_ADDR  (0x0E)
#define BNO055_MAG_DATA_X_MSB_ADDR  (0x0F)
#define BNO055_MAG_DATA_Y_LSB_ADDR  (0x10)
#define BNO055_MAG_DATA_Y_MSB_ADDR  (0x11)
#define BNO055_MAG_DATA_Z_LSB_ADDR  (0x12)
#define BNO055_MAG_DATA_Z_MSB_ADDR  (0x13)

// Gyroscope Angular Velocity Data
#define BNO055_GYR_DATA_X_LSB_ADDR  (0x14)
#define BNO055_GYR_DATA_X_MSB_ADDR  (0x15)
#define BNO055_GYR_DATA_Y_LSB_ADDR  (0x16)
#define BNO055_GYR_DATA_Y_MSB_ADDR  (0x17)
#define BNO055_GYR_DATA_Z_LSB_ADDR  (0x18)
#define BNO055_GYR_DATA_Z_MSB_ADDR  (0x19)

// Euler Orientation Angles
// Units: 1 degree = 16 LSBs (0.0625 deg/LSB)
#define BNO055_EULER_H_LSB_ADDR     (0x1A)
#define BNO055_EULER_H_MSB_ADDR     (0x1B)
#define BNO055_EULER_R_LSB_ADDR     (0x1C)
#define BNO055_EULER_R_MSB_ADDR     (0x1D)
#define BNO055_EULER_P_LSB_ADDR     (0x1E)
#define BNO055_EULER_P_MSB_ADDR     (0x1F)

// Linear Acceleration Data (Gravity subtracted)
#define BNO055_LIA_DATA_X_LSB_ADDR  (0x28)
#define BNO055_LIA_DATA_X_MSB_ADDR  (0x29)
#define BNO055_LIA_DATA_Y_LSB_ADDR  (0x2A)
#define BNO055_LIA_DATA_Y_MSB_ADDR  (0x2B)
#define BNO055_LIA_DATA_Z_LSB_ADDR  (0x2C)
#define BNO055_LIA_DATA_Z_MSB_ADDR  (0x2D)

// Status & Configuration Registers
#define BNO055_CALIB_STAT_ADDR      (0x35)
#define BNO055_SYS_STATUS_ADDR      (0x39)
#define BNO055_SYS_ERR_ADDR         (0x3A)
#define BNO055_UNIT_SEL_ADDR        (0x3B)
#define BNO055_OPR_MODE_ADDR        (0x3D)
#define BNO055_PWR_MODE_ADDR        (0x3E)
#define BNO055_SYS_TRIGGER_ADDR     (0x3F)

// Power Modes
#define BNO055_PWR_MODE_NORMAL      (0x00)
#define BNO055_PWR_MODE_LOWPOWER    (0x01)
#define BNO055_PWR_MODE_SUSPEND     (0x02)

// Operation Modes
#define BNO055_OPR_MODE_CONFIG      (0x00)
#define BNO055_OPR_MODE_ACCONLY     (0x01)
#define BNO055_OPR_MODE_MAGONLY     (0x02)
#define BNO055_OPR_MODE_GYRONLY     (0x03)
#define BNO055_OPR_MODE_ACCMAG      (0x04)
#define BNO055_OPR_MODE_ACCGYRO     (0x05)
#define BNO055_OPR_MODE_MAGGYRO     (0x06)
#define BNO055_OPR_MODE_AMG         (0x07)
#define BNO055_OPR_MODE_IMU         (0x08) // Gyro + Accel fusion (no mag)
#define BNO055_OPR_MODE_COMPASS     (0x09)
#define BNO055_OPR_MODE_M4G         (0x0A)
#define BNO055_OPR_MODE_NDOF_FMC_OFF (0x0B)
#define BNO055_OPR_MODE_NDOF        (0x0C) // Full 9-DOF fusion

// Expected Device ID
#define BNO055_CHIP_ID_VAL          (0xA0)

// Low-level I2C & Hardware Diagnostic Prototypes
void Init_I2C_BitBang(void);
void I2C_Bus_Recover(void);
void I2C_Get_Pin_States(unsigned char *sda_high, unsigned char *scl_high);
unsigned char I2C_Probe_Address(unsigned char addr_7bit);
unsigned char I2C_Scan_Bus(unsigned char *found_addrs, unsigned char max_addrs);
unsigned char I2C_Start(void);
void I2C_Stop(void);
unsigned char I2C_Write_Byte(unsigned char data);
unsigned char I2C_Read_Byte(unsigned char ack);

// BNO055 Driver Prototypes
unsigned char BNO055_Write_Register(unsigned char reg, unsigned char value);
unsigned char BNO055_Read_Register(unsigned char reg, unsigned char *value);
unsigned char BNO055_Read_Bytes(unsigned char reg, unsigned char *buffer, unsigned char length);

unsigned char Init_BNO055(void);
unsigned char BNO055_Is_Connected(void);
int BNO055_Get_Heading_Degrees(void);
int BNO055_Get_Yaw_Rate(void);
unsigned char BNO055_Read_Motion_Telemetry(int *heading_deg, int *yaw_rate_dps);
unsigned char BNO055_Get_Calib_Status(unsigned char *sys, unsigned char *gyr, unsigned char *acc, unsigned char *mag);

//------------------------------------------------------------------------------
// PID Closed-Loop Heading Controller
//------------------------------------------------------------------------------
typedef struct {
    int kp;             // Proportional gain
    int ki;             // Integral gain
    int kd;             // Derivative gain
    long integral;      // Accumulated error
    int last_error;     // Previous error
    int out_min;        // Min correction limit
    int out_max;        // Max correction limit
} PID_Controller_t;

void PID_Init(PID_Controller_t *pid, int kp, int ki, int kd, int out_min, int out_max);
void PID_Reset(PID_Controller_t *pid);
int PID_Compute_Heading_Error(int target_deg, int current_deg);
int PID_Compute(PID_Controller_t *pid, int error);

extern unsigned char bno055_present;
extern unsigned char bno055_chip_id;
extern unsigned char bno055_active_addr;
extern unsigned char bno055_opr_mode;
extern int bno055_current_heading;
extern int bno055_current_yaw_rate;

#endif /* BNO055_H_ */
