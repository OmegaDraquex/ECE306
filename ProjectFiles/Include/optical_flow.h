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

// Payload layout: 8 bytes total
// Byte 0: Delta X (Low byte)
// Byte 1: Delta X (High byte) - Signed 16-bit
// Byte 2: Delta Y (Low byte)
// Byte 3: Delta Y (High byte) - Signed 16-bit
// Byte 4: Surface Quality (SQUAL, 0..255)
// Byte 5: Health flags bitmask (SPI_OK, MOTION_BIT, SQUAL_OK, EXPOSURE_OK)
// Byte 6: Shutter (Low byte)
// Byte 7: Shutter (High byte) - Unsigned 16-bit
#define FLOW_BRIDGE_PACKET_LEN       (8)

#define FLOW_HEALTH_FLAG_SPI_OK      (0x01)
#define FLOW_HEALTH_FLAG_MOTION      (0x02)
#define FLOW_HEALTH_FLAG_SQUAL       (0x04)
#define FLOW_HEALTH_FLAG_EXPOSURE    (0x08)

#define FLOW_SQUAL_MIN               (20)
#define FLOW_STALL_POLL_LIMIT        (5)

typedef enum {
    FLOW_HEALTH_DISCONN = 0,
    FLOW_HEALTH_SPI_ERR,
    FLOW_HEALTH_LOW_QUAL,
    FLOW_HEALTH_DRIFT,
    FLOW_HEALTH_STALL,
    FLOW_HEALTH_OK
} Flow_Health_t;

// Driver interface functions
unsigned char Init_Flow_Sensor(void);
unsigned char Flow_Sensor_Is_Connected(void);
unsigned char Flow_Update_Odometry(void);
void Flow_Reset_Origin(void);
Flow_Health_t Flow_Get_Health(void);
void Flow_Format_Health_Line(char *buf10);
int Flow_Accum_To_Cm(long counts);

// Public state variables
extern unsigned char flow_sensor_present;
extern int flow_delta_x;
extern int flow_delta_y;
extern long flow_accum_x;
extern long flow_accum_y;
extern unsigned char flow_drift_error;
extern unsigned char flow_squal;
extern unsigned char flow_health_flags;
extern unsigned int flow_shutter;
extern Flow_Health_t flow_health_state;

#endif /* OPTICAL_FLOW_H_ */
