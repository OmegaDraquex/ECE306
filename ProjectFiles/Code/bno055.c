//==============================================================================
// File Name: bno055.c
// Description: Software bit-banged I2C driver and BNO055 IMU interface on:
//              - P2.0: SDA (Open-drain with internal/external pull-up)
//              - P3.4: SCL (J16 header / SMCLK test pin, open-drain with pull-up)
//              Features clock-stretching detection with timeout and safe fallback
//              when the BNO055 is not physically attached yet.
//
// Author: Anthony Bianchi
// Date: October 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/bno055.h"

// Connection and live telemetry flags
unsigned char bno055_present = FALSE;
unsigned char bno055_chip_id = 0x00;
int bno055_current_heading = 0;
int bno055_current_yaw_rate = 0;

// Internal timing delays for ~50kHz - 100kHz bit-banging at 8MHz MCLK
// Slowed to ~5us half-period (~60-80kHz) for margin with 3 devices + longer bus wiring
#define I2C_DELAY()             __delay_cycles(40)
#define I2C_CLOCK_STRETCH_LIMIT (4000)

#ifndef HOST_MOCK_I2C
//------------------------------------------------------------------------------
// Low-Level I2C Pin Control (Open-Drain Simulation)
// For Open-Drain:
//   To drive LOW: DIR=1 (Output), OUT=0
//   To release HIGH: DIR=0 (Input), OUT=1 (Internal pull-up enabled with REN=1)
//------------------------------------------------------------------------------
static void SCL_Low(void)
{
    P3DIR |= SMCLK;   // Drive output
    P3OUT &= ~SMCLK;  // Low
}

static unsigned char SCL_High_CheckStretch(void)
{
    unsigned int timeout = I2C_CLOCK_STRETCH_LIMIT;
    P3DIR &= ~SMCLK;  // Release to input (pulled high)
    P3OUT |= SMCLK;   // Keep pull-up enabled

    // Wait for slave to release clock stretch
    while (!(P3IN & SMCLK))
    {
        if (--timeout == 0)
        {
            return FALSE; // Clock stretch timeout
        }
    }
    return TRUE;
}

static void SDA_Low(void)
{
    P2DIR |= SLOW_CLK;   // Drive output
    P2OUT &= ~SLOW_CLK;  // Low
}

static void SDA_High(void)
{
    P2DIR &= ~SLOW_CLK;  // Release to input (pulled high)
    P2OUT |= SLOW_CLK;   // Keep pull-up enabled
}

static unsigned char SDA_Read(void)
{
    return (P2IN & SLOW_CLK) ? 1 : 0;
}
#endif /* HOST_MOCK_I2C */

//------------------------------------------------------------------------------
// Function: Init_I2C_BitBang
// Description: Configures P2.0 (SDA) and P3.4 (SCL) as GPIO open-drain with
//              pull-up resistors enabled.
//------------------------------------------------------------------------------
void Init_I2C_BitBang(void);
void I2C_Stop(void);

//------------------------------------------------------------------------------
// Function: I2C_Bus_Recover
// Description: If the MSP430 is reset mid-transaction, a slave can be left
//              holding SDA low (bus stuck until power cycle). Clock SCL up to
//              9 times until SDA releases, then issue a STOP.
//------------------------------------------------------------------------------
static void I2C_Bus_Recover(void)
{
#ifndef HOST_MOCK_I2C
    unsigned char k;
    for (k = 0; (k < 9) && !SDA_Read(); k++)
    {
        SCL_Low();
        I2C_DELAY();
        SCL_High_CheckStretch();
        I2C_DELAY();
    }
    SCL_Low();
    I2C_DELAY();
    I2C_Stop();
#endif
}

void Init_I2C_BitBang(void)
{
    // Configure P2.0 (SLOW_CLK pin reused for SDA)
    P2SEL0 &= ~SLOW_CLK;
    P2SEL1 &= ~SLOW_CLK;
    P2REN  |= SLOW_CLK;
    P2OUT  |= SLOW_CLK;
    P2DIR  &= ~SLOW_CLK; // Start released (High)

    // Configure P3.4 (SMCLK pin / J16 reused for SCL)
    P3SEL0 &= ~SMCLK;
    P3SEL1 &= ~SMCLK;
    P3REN  |= SMCLK;
    P3OUT  |= SMCLK;
    P3DIR  &= ~SMCLK; // Start released (High)
    I2C_Bus_Recover();

    I2C_DELAY();
}

#ifndef HOST_MOCK_I2C
//------------------------------------------------------------------------------
// Function: I2C_Start
// Description: Generates I2C START condition: SDA transitions High->Low while SCL is High.
//------------------------------------------------------------------------------
unsigned char I2C_Start(void)
{
    SDA_High();
    I2C_DELAY();
    if (!SCL_High_CheckStretch())
    {
        return FALSE;
    }
    I2C_DELAY();
    SDA_Low();
    I2C_DELAY();
    SCL_Low();
    I2C_DELAY();
    return TRUE;
}

//------------------------------------------------------------------------------
// Function: I2C_Stop
// Description: Generates I2C STOP condition: SDA transitions Low->High while SCL is High.
//------------------------------------------------------------------------------
void I2C_Stop(void)
{
    SDA_Low();
    I2C_DELAY();
    SCL_High_CheckStretch();
    I2C_DELAY();
    SDA_High();
    I2C_DELAY();
}

//------------------------------------------------------------------------------
// Function: I2C_Write_Byte
// Description: Sends one byte MSB first and returns ACK status (TRUE = ACK, FALSE = NACK).
//------------------------------------------------------------------------------
unsigned char I2C_Write_Byte(unsigned char data)
{
    unsigned char i;
    unsigned char ack;

    for (i = 0; i < 8; i++)
    {
        if (data & 0x80)
        {
            SDA_High();
        }
        else
        {
            SDA_Low();
        }
        I2C_DELAY();

        if (!SCL_High_CheckStretch())
        {
            return FALSE;
        }
        I2C_DELAY();

        SCL_Low();
        I2C_DELAY();
        data <<= 1;
    }

    // Read ACK from slave
    SDA_High(); // Release SDA
    I2C_DELAY();

    if (!SCL_High_CheckStretch())
    {
        return FALSE;
    }
    I2C_DELAY();

    ack = (SDA_Read() == 0) ? TRUE : FALSE; // Low = ACK

    SCL_Low();
    I2C_DELAY();

    return ack;
}

//------------------------------------------------------------------------------
// Function: I2C_Read_Byte
// Description: Reads one byte MSB first and sends ACK (if ack=TRUE) or NACK (if ack=FALSE).
//------------------------------------------------------------------------------
unsigned char I2C_Read_Byte(unsigned char ack)
{
    unsigned char i;
    unsigned char data = 0;

    SDA_High(); // Release SDA to be driven by slave
    I2C_DELAY();

    for (i = 0; i < 8; i++)
    {
        data <<= 1;
        if (!SCL_High_CheckStretch())
        {
            return 0xFF;
        }
        I2C_DELAY();

        if (SDA_Read())
        {
            data |= 1;
        }

        SCL_Low();
        I2C_DELAY();
    }

    // Send ACK or NACK
    if (ack)
    {
        SDA_Low();
    }
    else
    {
        SDA_High();
    }
    I2C_DELAY();

    if (!SCL_High_CheckStretch())
    {
        return data;
    }
    I2C_DELAY();

    SCL_Low();
    I2C_DELAY();
    SDA_High(); // Release SDA

    return data;
}
#endif /* HOST_MOCK_I2C */

//------------------------------------------------------------------------------
// High-Level BNO055 Register Access
//------------------------------------------------------------------------------
unsigned char BNO055_Write_Register(unsigned char reg, unsigned char value)
{
    if (!I2C_Start())
    {
        I2C_Stop();
        return FALSE;
    }
    if (!I2C_Write_Byte((BNO055_I2C_ADDR << 1) | 0x00)) // Write address
    {
        I2C_Stop();
        return FALSE;
    }
    if (!I2C_Write_Byte(reg))
    {
        I2C_Stop();
        return FALSE;
    }
    if (!I2C_Write_Byte(value))
    {
        I2C_Stop();
        return FALSE;
    }
    I2C_Stop();
    return TRUE;
}

unsigned char BNO055_Read_Register(unsigned char reg, unsigned char *value)
{
    return BNO055_Read_Bytes(reg, value, 1);
}

unsigned char BNO055_Read_Bytes(unsigned char reg, unsigned char *buffer, unsigned char length)
{
    unsigned char i;

    if (!I2C_Start())
    {
        I2C_Stop();
        return FALSE;
    }
    if (!I2C_Write_Byte((BNO055_I2C_ADDR << 1) | 0x00)) // Write address
    {
        I2C_Stop();
        return FALSE;
    }
    if (!I2C_Write_Byte(reg))
    {
        I2C_Stop();
        return FALSE;
    }

    // Repeated Start
    if (!I2C_Start())
    {
        I2C_Stop();
        return FALSE;
    }
    if (!I2C_Write_Byte((BNO055_I2C_ADDR << 1) | 0x01)) // Read address
    {
        I2C_Stop();
        return FALSE;
    }

    for (i = 0; i < length; i++)
    {
        // ACK all except last byte
        buffer[i] = I2C_Read_Byte((i == (length - 1)) ? FALSE : TRUE);
    }

    I2C_Stop();
    return TRUE;
}

//------------------------------------------------------------------------------
// Function: Init_BNO055
// Description: Probes and configures the Adafruit BNO055 IMU in IMU fusion mode.
//              If the device is not connected, it cleanly exits with
//              bno055_present = FALSE so other features continue running.
//------------------------------------------------------------------------------
unsigned char Init_BNO055(void)
{
    unsigned char chip_id = 0;
    unsigned int retry = 40; // 40 x 25ms = 1.0s (BNO055 needs ~650ms after power-on)
    unsigned char mode_rb = 0xFF;

    Init_I2C_BitBang();

    // Check device presence
    while (retry--)
    {
        if (BNO055_Read_Register(BNO055_CHIP_ID_ADDR, &chip_id))
        {
            bno055_chip_id = chip_id;
            if (chip_id == BNO055_CHIP_ID_VAL)
            {
                break;
            }
        }
        __delay_cycles(200000); // 25ms delay
    }

    if (chip_id != BNO055_CHIP_ID_VAL)
    {
        bno055_present = FALSE;
        return FALSE;
    }

    // Switch to CONFIG mode to configure
    BNO055_Write_Register(BNO055_OPR_MODE_ADDR, BNO055_OPR_MODE_CONFIG);
    __delay_cycles(200000); // 25ms

    // Set normal power mode
    BNO055_Write_Register(BNO055_PWR_MODE_ADDR, BNO055_PWR_MODE_NORMAL);
    __delay_cycles(80000);  // 10ms

    // Select Page 0
    BNO055_Write_Register(BNO055_PAGE_ID_ADDR, 0x00);

    // Set units: Celsius, Degrees, dps, m/s^2 (default 0x00)
    BNO055_Write_Register(BNO055_UNIT_SEL_ADDR, 0x00);

    // Switch to IMU mode (Gyro + Accel fusion, immune to motor magnets!)
    BNO055_Write_Register(BNO055_OPR_MODE_ADDR, BNO055_OPR_MODE_IMU);
    __delay_cycles(200000); // 25ms
    // Verify mode switch landed; else chip stays in CONFIG and fusion data reads all zeros
    for (retry = 0; retry < 3; retry++)
    {
        if (BNO055_Read_Register(BNO055_OPR_MODE_ADDR, &mode_rb) && ((mode_rb & 0x0F) == BNO055_OPR_MODE_IMU))
        {
            break;
        }
        BNO055_Write_Register(BNO055_OPR_MODE_ADDR, BNO055_OPR_MODE_IMU);
        __delay_cycles(200000); // 25ms
    }
    __delay_cycles(200000); // 25ms

    bno055_present = TRUE;
    return TRUE;
}

unsigned char BNO055_Is_Connected(void)
{
    return bno055_present;
}

//------------------------------------------------------------------------------
// Function: BNO055_Get_Heading_Degrees
// Description: Reads 16-bit fused Euler Heading angle and converts to 0..359 degrees.
//------------------------------------------------------------------------------
int BNO055_Get_Heading_Degrees(void)
{
    unsigned char buf[2];
    unsigned int raw_heading;

    if (!bno055_present)
    {
        return 0;
    }

    if (BNO055_Read_Bytes(BNO055_EULER_H_LSB_ADDR, buf, 2))
    {
        raw_heading = ((unsigned int)buf[1] << 8) | (unsigned int)buf[0];
        // 1 degree = 16 LSBs (0..5759 unsigned counts -> 0..359 degrees)
        bno055_current_heading = (int)(raw_heading >> 4);
        if (bno055_current_heading >= 360)
        {
            bno055_current_heading %= 360;
        }
    }
    return bno055_current_heading;
}

//------------------------------------------------------------------------------
// Function: BNO055_Get_Yaw_Rate
// Description: Reads instantaneous Z-axis angular velocity in deg/sec.
//------------------------------------------------------------------------------
int BNO055_Get_Yaw_Rate(void)
{
    unsigned char buf[2];
    int raw_rate;

    if (!bno055_present)
    {
        return 0;
    }

    if (BNO055_Read_Bytes(BNO055_GYR_DATA_Z_LSB_ADDR, buf, 2))
    {
        raw_rate = (int)((unsigned int)buf[0] | ((unsigned int)buf[1] << 8));
        // 1 dps = 16 LSBs
        bno055_current_yaw_rate = (raw_rate >> 4);
    }
    return bno055_current_yaw_rate;
}

//------------------------------------------------------------------------------
// Function: BNO055_Read_Motion_Telemetry
// Description: Reads 4 contiguous registers starting at 0x18:
//              - 0x18, 0x19: Gyroscope Z-axis angular velocity (LSB, MSB)
//              - 0x1A, 0x1B: Fused Euler Heading angle (LSB, MSB)
//              Reduces I2C bus traffic and CPU spin by combining heading & yaw
//              into a single multi-byte transaction.
//------------------------------------------------------------------------------
unsigned char BNO055_Read_Motion_Telemetry(int *heading_deg, int *yaw_rate_dps)
{
    unsigned char buf[4];
    unsigned int raw_heading;
    int raw_yaw;

    if (!bno055_present)
    {
        if (heading_deg) *heading_deg = 0;
        if (yaw_rate_dps) *yaw_rate_dps = 0;
        return FALSE;
    }

    if (BNO055_Read_Bytes(BNO055_GYR_DATA_Z_LSB_ADDR, buf, 4))
    {
        raw_yaw = (int)(short)((unsigned int)buf[0] | ((unsigned int)buf[1] << 8));
        bno055_current_yaw_rate = (raw_yaw >> 4);

        raw_heading = ((unsigned int)buf[3] << 8) | (unsigned int)buf[2];
        bno055_current_heading = (int)(raw_heading >> 4);
        if (bno055_current_heading >= 360)
        {
            bno055_current_heading %= 360;
        }

        if (heading_deg) *heading_deg = bno055_current_heading;
        if (yaw_rate_dps) *yaw_rate_dps = bno055_current_yaw_rate;
        return TRUE;
    }

    return FALSE;
}

//------------------------------------------------------------------------------
// Function: BNO055_Get_Calib_Status
// Description: Reads BNO055 calibration status register (0x35):
//              Bits [7:6] = System calib (0..3)
//              Bits [5:4] = Gyro calib (0..3)
//              Bits [3:2] = Accel calib (0..3)
//              Bits [1:0] = Mag calib (0..3)
//------------------------------------------------------------------------------
unsigned char BNO055_Get_Calib_Status(unsigned char *sys, unsigned char *gyr, unsigned char *acc, unsigned char *mag)
{
    unsigned char stat = 0;

    if (!bno055_present)
    {
        if (sys) *sys = 0;
        if (gyr) *gyr = 0;
        if (acc) *acc = 0;
        if (mag) *mag = 0;
        return FALSE;
    }

    if (BNO055_Read_Register(BNO055_CALIB_STAT_ADDR, &stat))
    {
        if (sys) *sys = (stat >> 6) & 0x03;
        if (gyr) *gyr = (stat >> 4) & 0x03;
        if (acc) *acc = (stat >> 2) & 0x03;
        if (mag) *mag = stat & 0x03;
        return TRUE;
    }
    return FALSE;
}

//------------------------------------------------------------------------------
// Function: PID_Init
// Description: Initializes PID controller parameters and resets state.
//------------------------------------------------------------------------------
void PID_Init(PID_Controller_t *pid, int kp, int ki, int kd, int out_min, int out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->out_min = out_min;
    pid->out_max = out_max;
    PID_Reset(pid);
}

//------------------------------------------------------------------------------
// Function: PID_Reset
// Description: Clears accumulated integral and derivative error memory.
//------------------------------------------------------------------------------
void PID_Reset(PID_Controller_t *pid)
{
    pid->integral = 0;
    pid->last_error = 0;
}

//------------------------------------------------------------------------------
// Function: PID_Compute_Heading_Error
// Description: Computes shortest signed angular difference between target & current (-180..180)
//------------------------------------------------------------------------------
int PID_Compute_Heading_Error(int target_deg, int current_deg)
{
    int error = target_deg - current_deg;
    while (error > 180)
    {
        error -= 360;
    }
    while (error < -180)
    {
        error += 360;
    }
    return error;
}

//------------------------------------------------------------------------------
// Function: PID_Compute
// Description: Calculates PID correction term with anti-windup clamping.
//------------------------------------------------------------------------------
int PID_Compute(PID_Controller_t *pid, int error)
{
    long p_term;
    long i_term;
    long d_term;
    long output;
    int derivative;

    // Proportional term
    p_term = (long)pid->kp * error;

    // Integral term with anti-windup clamp
    pid->integral += error;
    if (pid->integral > PID_INTEGRAL_MAX)
    {
        pid->integral = PID_INTEGRAL_MAX;
    }
    else if (pid->integral < -PID_INTEGRAL_MAX)
    {
        pid->integral = -PID_INTEGRAL_MAX;
    }
    // Shift by 4 (~/16) to scale integral gain cleanly without division
    i_term = ((long)pid->ki * pid->integral) >> 4;

    // Derivative term
    derivative = error - pid->last_error;
    pid->last_error = error;
    d_term = (long)pid->kd * derivative;

    output = p_term + i_term + d_term;

    if (output > pid->out_max)
    {
        output = pid->out_max;
    }
    else if (output < pid->out_min)
    {
        output = pid->out_min;
    }

    return (int)output;
}

