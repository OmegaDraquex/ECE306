//==============================================================================
// File Name: bno055.c
// Description: Software bit-banged I2C driver, bus scanner, electrical pin
//              diagnostics, and self-healing BNO055 IMU interface on:
//              - P2.0: SDA (Open-drain with internal/external pull-up)
//              - P3.4: SCL (J16 header / SMCLK test pin, open-drain with pull-up)
//              Features automatic 0x28/0x29 address detection, OPR_MODE=0x08
//              verification & self-healing, and bus recovery.
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/bno055.h"
#include "Include/serial.h"

// Connection and live telemetry flags
unsigned char bno055_present     = FALSE;
unsigned char bno055_chip_id     = 0x00;
unsigned char bno055_active_addr = BNO055_I2C_ADDR_LO;
unsigned char bno055_opr_mode    = 0x00;
int bno055_current_heading       = 0;
int bno055_current_yaw_rate      = 0;

// Internal timing delays for ~40kHz bit-banging at 8MHz MCLK
// Increased to 80 cycles (10us) so high-capacitance 3-device bus rises cleanly
// to 3.3V before sampling SDA or SCL!
#define I2C_DELAY()             __delay_cycles(80)
#define I2C_CLOCK_STRETCH_LIMIT (40000)

#ifndef HOST_MOCK_I2C
static unsigned short i2c_saved_sr = 0;

//------------------------------------------------------------------------------
// Low-Level I2C Pin Control (Open-Drain Simulation)
//------------------------------------------------------------------------------
static void SCL_Low(void)
{
    P3DIR |= SMCLK;
    P3OUT &= ~SMCLK;
}

static unsigned char SCL_High_CheckStretch(void)
{
    unsigned int timeout = I2C_CLOCK_STRETCH_LIMIT;
    P3DIR &= ~SMCLK;
    P3OUT |= SMCLK;
    // Allow 8 CPU cycles (1us) for SCL RC rise time + slave clock stretch assertion
    __delay_cycles(8);

    while (!(P3IN & SMCLK))
    {
        if (--timeout == 0)
        {
            return FALSE;
        }
        Serial_Poll_UCA0_RX();
    }
    return TRUE;
}

static void SDA_Low(void)
{
    P2DIR |= SLOW_CLK;
    P2OUT &= ~SLOW_CLK;
}

static void SDA_High(void)
{
    P2DIR &= ~SLOW_CLK;
    P2OUT |= SLOW_CLK;
}

static unsigned char SDA_Read(void)
{
    return (P2IN & SLOW_CLK) ? 1 : 0;
}
#endif /* HOST_MOCK_I2C */

//------------------------------------------------------------------------------
// Function: I2C_Bus_Recover
// Description: Unsticks any I2C slave holding SDA low mid-byte by clocking a
//              full 9-clock byte + NACK sequence (or up to 18 clocks if needed)
//              with SDA held high, followed by a clean STOP condition.
//              Never terminates mid-byte on a '1' data bit.
// Inputs: None
// Outputs: None
// Globals: None
//------------------------------------------------------------------------------
void I2C_Bus_Recover(void)
{
#ifndef HOST_MOCK_I2C
    unsigned char byte_try;
    unsigned char bit_clk;
    unsigned short sr = __get_SR_register();
    __bic_SR_register(GIE);

    SDA_High();
    I2C_DELAY();

    // If bus is already idle HIGH (SDA=1, SCL=1), do NOT clock dummy pulses!
    if (SDA_Read() && (P3IN & SMCLK))
    {
        __bis_SR_register(sr & GIE);
        return;
    }

    // Standard I2C-bus specification UM10204 Section 3.1.16 Bus Clear:
    // Clock full 9-bit frames (up to 4 frames) with SDA held HIGH (NACK)
    // before issuing a STOP condition. Never issue STOP mid-byte on a '1' data bit!
    for (byte_try = 0; byte_try < 4; byte_try++)
    {
        SDA_High();
        for (bit_clk = 0; bit_clk < 9; bit_clk++)
        {
            SCL_Low();
            __delay_cycles(200);
            if (!SCL_High_CheckStretch())
            {
                __bis_SR_register(sr & GIE);
                return;
            }
            __delay_cycles(200);
            Serial_Poll_UCA0_RX();
        }

        // Issue a clean STOP condition at the end of the 9-clock frame
        SCL_Low();
        __delay_cycles(200);
        SDA_Low();
        __delay_cycles(200);
        if (!SCL_High_CheckStretch())
        {
            SDA_High();
            __bis_SR_register(sr & GIE);
            return;
        }
        __delay_cycles(200);
        SDA_High();
        __delay_cycles(400);

        if (SDA_Read() && (P3IN & SMCLK))
        {
            __bis_SR_register(sr & GIE);
            return;
        }
    }

    __bis_SR_register(sr & GIE);
#endif
}

//------------------------------------------------------------------------------
// Function: Init_I2C_BitBang
// Description: Configures P2.0 (SDA) and P3.4 (SCL) as GPIO open-drain with
//              pull-up resistors enabled and performs a 9-clock bus recovery.
// Inputs: None
// Outputs: None
// Globals: P2SEL0, P2SEL1, P2REN, P2OUT, P2DIR, P3SEL0, P3SEL1, P3REN, P3OUT, P3DIR
//------------------------------------------------------------------------------
void Init_I2C_BitBang(void)
{
    // Configure P2.0 (SLOW_CLK pin reused for SDA)
    P2SEL0 &= ~SLOW_CLK;
    P2SEL1 &= ~SLOW_CLK;
    P2REN  |= SLOW_CLK;
    P2OUT  |= SLOW_CLK;
    P2DIR  &= ~SLOW_CLK;

    // Configure P3.4 (SMCLK pin / J16 reused for SCL)
    P3SEL0 &= ~SMCLK;
    P3SEL1 &= ~SMCLK;
    P3REN  |= SMCLK;
    P3OUT  |= SMCLK;
    P3DIR  &= ~SMCLK;

    I2C_Bus_Recover();
    I2C_DELAY();
}

//------------------------------------------------------------------------------
// Function: I2C_Get_Pin_States
// Description: Releases SDA (P2.0) and SCL (P3.4) with pull-ups enabled and
//              samples the physical pin logic levels to detect stuck-low shorts.
// Inputs: sda_high - Pointer to receive 1 if SDA is HIGH, 0 if stuck LOW
//         scl_high - Pointer to receive 1 if SCL is HIGH, 0 if stuck LOW
// Outputs: None
// Globals: P2IN, P3IN
//------------------------------------------------------------------------------
void I2C_Get_Pin_States(unsigned char *sda_high, unsigned char *scl_high)
{
    P2DIR &= ~SLOW_CLK;
    P2REN |= SLOW_CLK;
    P2OUT |= SLOW_CLK;

    P3DIR &= ~SMCLK;
    P3REN |= SMCLK;
    P3OUT |= SMCLK;
    I2C_DELAY();

    if (sda_high)
    {
        *sda_high = (P2IN & SLOW_CLK) ? 1 : 0;
    }
    if (scl_high)
    {
        *scl_high = (P3IN & SMCLK) ? 1 : 0;
    }
}

//------------------------------------------------------------------------------
// Function: I2C_Probe_Address
// Description: Probes a single 7-bit I2C slave address and returns TRUE only
//              if the bus is idle HIGH before and after the probe and the slave
//              actively pulls SDA low on the ACK clock. Completes a full frame
//              so microcontroller-based slaves (BNO055, VL53L0X, XIAO) never
//              hang waiting for a register or read byte.
// Inputs: addr_7bit - 7-bit I2C slave address (0x08..0x77)
// Outputs: TRUE if slave genuinely ACKed, FALSE if NACK or bus stuck low
// Globals: None
//------------------------------------------------------------------------------
unsigned char I2C_Probe_Address(unsigned char addr_7bit)
{
    unsigned char ack = FALSE;
    unsigned char sda_hi = 1;
    unsigned char scl_hi = 1;
    unsigned char i;

    I2C_Get_Pin_States(&sda_hi, &scl_hi);
    if (!sda_hi || !scl_hi)
    {
        I2C_Bus_Recover();
        I2C_Get_Pin_States(&sda_hi, &scl_hi);
        if (!sda_hi || !scl_hi)
        {
            return FALSE;
        }
    }

    if (!I2C_Start())
    {
        I2C_Stop();
        return FALSE;
    }

    if (addr_7bit == 0x30)
    {
        // XIAO SAMD21 bridge only registers Wire.onRequest(requestEvent),
        // so it must be probed with an 8-byte Read packet (0x61)!
        ack = I2C_Write_Byte((unsigned char)((addr_7bit << 1) | 0x01));
        if (ack)
        {
            for (i = 0; i < 8; i++)
            {
                (void)I2C_Read_Byte((i == 7) ? FALSE : TRUE);
            }
        }
    }
    else
    {
        // Standard register slaves: send Write address + register 0x00
        ack = I2C_Write_Byte((unsigned char)(addr_7bit << 1));
        if (ack)
        {
            (void)I2C_Write_Byte(0x00);
        }
    }

    I2C_Stop();
    __delay_cycles(400);

    // Verify SDA returned HIGH after STOP (reject stuck-low false ACKs)
    I2C_Get_Pin_States(&sda_hi, &scl_hi);
    if (!sda_hi)
    {
        I2C_Bus_Recover();
        return FALSE;
    }

    return ack;
}

//------------------------------------------------------------------------------
// Function: I2C_Scan_Bus
// Description: Sweeps all standard 7-bit I2C addresses (0x08..0x77), stores up
//              to max_addrs ACKed addresses in found_addrs[], and returns the
//              total number of responding devices on the bus.
// Inputs: found_addrs - Output array of responding 7-bit addresses
//         max_addrs   - Capacity of found_addrs array
// Outputs: Total count of ACKed I2C addresses
// Globals: None
//------------------------------------------------------------------------------
unsigned char I2C_Scan_Bus(unsigned char *found_addrs, unsigned char max_addrs)
{
    unsigned char addr;
    unsigned char count = 0;
    unsigned char sda_hi = 1;
    unsigned char scl_hi = 1;

    Init_I2C_BitBang();
    I2C_Get_Pin_States(&sda_hi, &scl_hi);
    if (!sda_hi || !scl_hi)
    {
        return 0;
    }

    for (addr = I2C_SCAN_ADDR_MIN; addr <= I2C_SCAN_ADDR_MAX; addr++)
    {
        if (I2C_Probe_Address(addr))
        {
            if (found_addrs != 0 && count < max_addrs)
            {
                found_addrs[count] = addr;
            }
            count++;
        }
    }
    return count;
}

#ifndef HOST_MOCK_I2C
//------------------------------------------------------------------------------
// Function: I2C_Start
// Description: Generates I2C START condition: SDA transitions High->Low while
//              SCL is High. Verifies SDA is not stuck low before pulling low.
//------------------------------------------------------------------------------
unsigned char I2C_Start(void)
{
    i2c_saved_sr = __get_SR_register();
    __bic_SR_register(GIE);

    SDA_High();
    I2C_DELAY();
    if (!SCL_High_CheckStretch())
    {
        __bis_SR_register(i2c_saved_sr & GIE);
        return FALSE;
    }
    I2C_DELAY();
    if (!SDA_Read())
    {
        __bis_SR_register(i2c_saved_sr & GIE);
        return FALSE;
    }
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
    SCL_Low();
    I2C_DELAY();
    SDA_Low();
    I2C_DELAY();
    SCL_High_CheckStretch();
    I2C_DELAY();
    SDA_High();
    I2C_DELAY();

    __bis_SR_register(i2c_saved_sr & GIE);
}

//------------------------------------------------------------------------------
// Function: I2C_Write_Byte
// Description: Sends one byte MSB first and returns ACK status (TRUE = ACK,
//              FALSE = NACK or bus stuck low on a '1' bit).
//------------------------------------------------------------------------------
unsigned char I2C_Write_Byte(unsigned char data)
{
    unsigned char i;
    unsigned char ack;
    unsigned char bit_one;

    for (i = 0; i < 8; i++)
    {
        bit_one = (data & 0x80) ? 1 : 0;
        if (bit_one)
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
            SCL_Low();
            return FALSE;
        }
        I2C_DELAY();

        SCL_Low();
        I2C_DELAY();
        Serial_Poll_UCA0_RX();
        data <<= 1;
    }

    SDA_High();
    I2C_DELAY();

    if (!SCL_High_CheckStretch())
    {
        SCL_Low();
        return FALSE;
    }
    I2C_DELAY();

    ack = (SDA_Read() == 0) ? TRUE : FALSE;

    SCL_Low();
    I2C_DELAY();
    Serial_Poll_UCA0_RX();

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

    SDA_High();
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
        Serial_Poll_UCA0_RX();
    }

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
    __delay_cycles(160); // Hold ACK/NACK 20us after SCL falling edge before releasing SDA!
    SDA_High();
    I2C_DELAY();
    Serial_Poll_UCA0_RX();

    return data;
}
#endif /* HOST_MOCK_I2C */

//------------------------------------------------------------------------------
// High-Level BNO055 Register Access (uses bno055_active_addr: 0x28 or 0x29)
//------------------------------------------------------------------------------
unsigned char BNO055_Write_Register(unsigned char reg, unsigned char value)
{
    if (!I2C_Start())
    {
        I2C_Stop();
        return FALSE;
    }
    if (!I2C_Write_Byte((unsigned char)((bno055_active_addr << 1) | 0x00)))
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
    __delay_cycles(400);
    return TRUE;
}

unsigned char BNO055_Read_Register(unsigned char reg, unsigned char *value)
{
    return BNO055_Read_Bytes(reg, value, 1);
}

unsigned char BNO055_Read_Bytes(unsigned char reg, unsigned char *buffer, unsigned char length)
{
    unsigned char i;
    unsigned char sda_hi = 1;
    unsigned char scl_hi = 1;

    if (!I2C_Start())
    {
        I2C_Stop();
        I2C_Bus_Recover();
        return FALSE;
    }
    if (!I2C_Write_Byte((unsigned char)((bno055_active_addr << 1) | 0x00)))
    {
        I2C_Stop();
        return FALSE;
    }
    if (!I2C_Write_Byte(reg))
    {
        I2C_Stop();
        return FALSE;
    }

    // Issue STOP + setup pause before Read START so BNO055 latches register
    I2C_Stop();
    __delay_cycles(400); // 50us bus-free time (t_BUF)

    if (!I2C_Start())
    {
        I2C_Stop();
        I2C_Bus_Recover();
        return FALSE;
    }
    if (!I2C_Write_Byte((unsigned char)((bno055_active_addr << 1) | 0x01)))
    {
        I2C_Stop();
        return FALSE;
    }

    for (i = 0; i < length; i++)
    {
        buffer[i] = I2C_Read_Byte((i == (length - 1)) ? FALSE : TRUE);
    }

    I2C_Stop();
    __delay_cycles(400); // 50us bus-free time (t_BUF)

    // Verify SDA is released HIGH after STOP (detect mid-read bus lock immediately)
    I2C_Get_Pin_States(&sda_hi, &scl_hi);
    if (!sda_hi)
    {
        I2C_Bus_Recover();
        return FALSE;
    }
    return TRUE;
}

//------------------------------------------------------------------------------
// Function: Init_BNO055
// Description: Probes both 0x28 (ADR=0) and 0x29 (ADR=1) for the BNO055 Chip ID
//              (0xA0) with fast non-blocking retries, preserves IMU fusion mode
//              (0x08) if already running, or configures and verifies 0x08.
//------------------------------------------------------------------------------
unsigned char Init_BNO055(void)
{
    unsigned char chip_id = 0;
    unsigned char retry;
    unsigned char mode_rb = 0xFF;

    Init_I2C_BitBang();

    bno055_chip_id = 0x00;
    bno055_opr_mode = 0x00;

    // Fast 3-attempt probe at primary BNO055 address (0x28; 0x29 is VL53L0X)
    bno055_active_addr = BNO055_I2C_ADDR_LO;
    for (retry = 0; retry < 3; retry++)
    {
        if (BNO055_Read_Register(BNO055_CHIP_ID_ADDR, &chip_id))
        {
            bno055_chip_id = chip_id;
            if (chip_id == BNO055_CHIP_ID_VAL)
            {
                break;
            }
        }

        I2C_Bus_Recover();
        __delay_cycles(40000); // 5ms delay between fast retries
    }

    if (chip_id != BNO055_CHIP_ID_VAL)
    {
        bno055_present = FALSE;
        return FALSE;
    }

    // Check if the BNO055 is already running in IMU fusion mode (0x08);
    // if so, preserve its active fusion state without resetting to CONFIG mode!
    if (BNO055_Read_Register(BNO055_OPR_MODE_ADDR, &mode_rb))
    {
        bno055_opr_mode = (unsigned char)(mode_rb & 0x0F);
        if (bno055_opr_mode == BNO055_OPR_MODE_IMU)
        {
            bno055_present = TRUE;
            return TRUE;
        }
    }

    // Switch to CONFIG mode to configure registers (datasheet requires >=19ms)
    BNO055_Write_Register(BNO055_OPR_MODE_ADDR, BNO055_OPR_MODE_CONFIG);
    __delay_cycles(200000); // 25ms

    // Set normal power mode
    BNO055_Write_Register(BNO055_PWR_MODE_ADDR, BNO055_PWR_MODE_NORMAL);
    __delay_cycles(80000);  // 10ms

    // Select Page 0 and standard units (Degrees, dps, m/s^2)
    BNO055_Write_Register(BNO055_PAGE_ID_ADDR, 0x00);
    BNO055_Write_Register(BNO055_UNIT_SEL_ADDR, 0x00);

    // Switch to IMU fusion mode (0x08: Gyro + Accel fusion)
    BNO055_Write_Register(BNO055_OPR_MODE_ADDR, BNO055_OPR_MODE_IMU);
    __delay_cycles(200000); // 25ms

    for (retry = 0; retry < 3; retry++)
    {
        if (BNO055_Read_Register(BNO055_OPR_MODE_ADDR, &mode_rb))
        {
            bno055_opr_mode = (unsigned char)(mode_rb & 0x0F);
            if (bno055_opr_mode == BNO055_OPR_MODE_IMU)
            {
                break;
            }
        }
        BNO055_Write_Register(BNO055_OPR_MODE_ADDR, BNO055_OPR_MODE_IMU);
        __delay_cycles(200000);
    }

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
        bno055_current_heading = (int)(raw_heading >> 4);
        while (bno055_current_heading >= 360)
        {
            bno055_current_heading -= 360;
        }
    }
    else
    {
        bno055_present = FALSE;
        I2C_Bus_Recover();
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
        raw_rate = (int)(short)((unsigned int)buf[0] | ((unsigned int)buf[1] << 8));
        bno055_current_yaw_rate = (raw_rate >> 4);
    }
    else
    {
        bno055_present = FALSE;
        I2C_Bus_Recover();
    }
    return bno055_current_yaw_rate;
}

//------------------------------------------------------------------------------
// Function: BNO055_Read_Motion_Telemetry
// Description: Reads 4 contiguous registers starting at 0x18 (Gyro Z rate +
//              Euler Heading) in a single burst transaction to avoid clock-stretch
//              collisions during rapid rotation. If both values read 0, verifies
//              OPR_MODE (0x3D) and self-heals if reset to CONFIG_MODE (0x00).
//------------------------------------------------------------------------------
// Shared decoder + OPR_MODE brownout self-healing helper for 4-byte burst reads
static void BNO055_Decode_Motion_Buf(const unsigned char *buf,
                                     int *heading_deg, int *yaw_rate_dps)
{
    static unsigned char bno_zero_polls = 0;
    int raw_yaw = (int)(short)((unsigned int)buf[0] | ((unsigned int)buf[1] << 8));
    unsigned int raw_heading = ((unsigned int)buf[3] << 8) | (unsigned int)buf[2];

    if (raw_yaw == 0 && raw_heading == 0U)
    {
        if ((++bno_zero_polls & 0x07U) == 1U)
        {
            unsigned char mode_rb = 0;
            if (BNO055_Read_Register(BNO055_OPR_MODE_ADDR, &mode_rb))
            {
                bno055_opr_mode = (unsigned char)(mode_rb & 0x0FU);
                if (bno055_opr_mode != BNO055_OPR_MODE_IMU)
                {
                    if (BNO055_Write_Register(BNO055_OPR_MODE_ADDR, BNO055_OPR_MODE_IMU))
                    {
                        unsigned char retry_buf[4];
                        __delay_cycles(200000);
                        bno055_opr_mode = BNO055_OPR_MODE_IMU;
                        if (BNO055_Read_Bytes(BNO055_GYR_DATA_Z_LSB_ADDR, retry_buf, 4))
                        {
                            raw_yaw = (int)(short)((unsigned int)retry_buf[0] | ((unsigned int)retry_buf[1] << 8));
                            raw_heading = ((unsigned int)retry_buf[3] << 8) | (unsigned int)retry_buf[2];
                        }
                    }
                }
            }
        }
    }
    else
    {
        bno_zero_polls = 0;
    }

    bno055_current_yaw_rate = (raw_yaw >> 4);
    bno055_current_heading  = (int)(raw_heading >> 4);
    while (bno055_current_heading >= 360)
    {
        bno055_current_heading -= 360;
    }

    if (heading_deg) *heading_deg = bno055_current_heading;
    if (yaw_rate_dps) *yaw_rate_dps = bno055_current_yaw_rate;
}

unsigned char BNO055_Read_Motion_Telemetry(int *heading_deg, int *yaw_rate_dps)
{
    unsigned char buf[4];

    if (!bno055_present)
    {
        if (heading_deg) *heading_deg = 0;
        if (yaw_rate_dps) *yaw_rate_dps = 0;
        return FALSE;
    }

    if (BNO055_Read_Bytes(BNO055_GYR_DATA_Z_LSB_ADDR, buf, 4))
    {
        BNO055_Decode_Motion_Buf(buf, heading_deg, yaw_rate_dps);
        return TRUE;
    }

    // Single immediate retry after bus recovery before declaring disconnect
    I2C_Bus_Recover();
    if (BNO055_Read_Bytes(BNO055_GYR_DATA_Z_LSB_ADDR, buf, 4))
    {
        BNO055_Decode_Motion_Buf(buf, heading_deg, yaw_rate_dps);
        return TRUE;
    }

    bno055_present = FALSE;
    return FALSE;
}

//------------------------------------------------------------------------------
// Function: BNO055_Get_Calib_Status
// Description: Reads BNO055 calibration status register (0x35).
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

    bno055_present = FALSE;
    I2C_Bus_Recover();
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

    p_term = (long)pid->kp * error;

    pid->integral += error;
    if (pid->integral > PID_INTEGRAL_MAX)
    {
        pid->integral = PID_INTEGRAL_MAX;
    }
    else if (pid->integral < -PID_INTEGRAL_MAX)
    {
        pid->integral = -PID_INTEGRAL_MAX;
    }
    i_term = ((long)pid->ki * pid->integral) >> 4;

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
