//==============================================================================
// File Name: optical_flow.h
// Description: Optical Flow ground-truth odometry interface for the PMW3901
//              sensor bridged via Seeed Studio XIAO SAMD21 I2C slave at 0x30.
//              Communicates over shared I2C bus:
//              - P2.0: SDA
//              - P3.4: SCL
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#ifndef OPTICAL_FLOW_H_
#define OPTICAL_FLOW_H_

#include "msp430.h"

// I2C Slave Address of Seeed Studio XIAO SAMD21 Bridge
#define FLOW_BRIDGE_I2C_ADDR         (0x30)

// Payload layout: 4 bytes total
// Byte 0: Delta X (Low byte)
// Byte 1: Delta X (High byte) - Signed 16-bit
// Byte 2: Delta Y (Low byte)
// Byte 3: Delta Y (High byte) - Signed 16-bit

// Driver interface functions
unsigned char Init_Flow_Sensor(void);
unsigned char Flow_Sensor_Is_Connected(void);
unsigned char Flow_Update_Odometry(void);
void Flow_Reset_Origin(void);

// Public state variables
extern unsigned char flow_sensor_present;
extern int flow_delta_x;
extern int flow_delta_y;
extern long flow_accum_x;
extern long flow_accum_y;
extern unsigned char flow_drift_error;

#endif /* OPTICAL_FLOW_H_ */
