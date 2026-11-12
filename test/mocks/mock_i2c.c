//==============================================================================
// File Name: mock_i2c.c
// Description: Controllable I2C bus simulation for host unit testing.
//==============================================================================

#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/bno055.h"
#include "Include/vl53l0x.h"
#include "Include/optical_flow.h"
#include "test/mocks/mock_i2c.h"
#include <string.h>

static unsigned char mock_bno055_present = TRUE;
static unsigned char mock_bno055_addr = BNO055_I2C_ADDR_LO;
static unsigned char mock_bno055_opr_mode = BNO055_OPR_MODE_IMU;
static int mock_heading_deg = 90;
static int mock_yaw_dps = 0;

static unsigned char mock_vl53l0x_present = TRUE;
static unsigned char mock_vl53l0x_ready   = TRUE;
static unsigned int mock_distance_mm = 250;
static unsigned char mock_vl53l0x_stop_var = 0x5A;

static unsigned char mock_flow_present = TRUE;
static int mock_flow_dx = 15;
static int mock_flow_dy = -8;
static unsigned char mock_flow_squal = 64;
static unsigned char mock_flow_health = (FLOW_HEALTH_FLAG_SPI_OK | FLOW_HEALTH_FLAG_MOTION | FLOW_HEALTH_FLAG_SQUAL | FLOW_HEALTH_FLAG_EXPOSURE);
static unsigned int  mock_flow_shutter = 1200;

static unsigned char expect_addr = 1;
static unsigned char active_slave_addr = 0;
static unsigned char active_reg = 0;
static unsigned char has_reg = 0;
static unsigned char is_read_phase = 0;
static unsigned char read_byte_idx = 0;

void Mock_I2C_Reset(void)
{
    mock_bno055_present = TRUE;
    mock_bno055_addr = BNO055_I2C_ADDR_LO;
    mock_bno055_opr_mode = BNO055_OPR_MODE_IMU;
    mock_heading_deg = 90;
    mock_yaw_dps = 0;

    mock_vl53l0x_present = TRUE;
    mock_vl53l0x_ready = TRUE;
    mock_distance_mm = 250;
    mock_vl53l0x_stop_var = 0x5A;

    mock_flow_present = TRUE;
    mock_flow_dx = 15;
    mock_flow_dy = -8;
    mock_flow_squal = 64;
    mock_flow_health = (FLOW_HEALTH_FLAG_SPI_OK | FLOW_HEALTH_FLAG_MOTION | FLOW_HEALTH_FLAG_SQUAL | FLOW_HEALTH_FLAG_EXPOSURE);
    mock_flow_shutter = 1200;

    expect_addr = 1;
    active_slave_addr = 0;
    active_reg = 0;
    has_reg = 0;
    is_read_phase = 0;
    read_byte_idx = 0;

    // Default P2IN / P3IN pull-ups high for I2C_Get_Pin_States()
    P2IN |= SLOW_CLK;
    P3IN |= SMCLK;
}

void Mock_I2C_Set_BNO055_Present(unsigned char present, int heading_deg, int yaw_dps)
{
    mock_bno055_present = present;
    mock_heading_deg = heading_deg;
    mock_yaw_dps = yaw_dps;
}

void Mock_I2C_Set_BNO055_Address(unsigned char addr_7bit)
{
    mock_bno055_addr = addr_7bit;
}

void Mock_I2C_Set_BNO055_Opr_Mode(unsigned char opr_mode)
{
    mock_bno055_opr_mode = opr_mode;
}

unsigned char Mock_I2C_Get_BNO055_Opr_Mode(void)
{
    return mock_bno055_opr_mode;
}

void Mock_I2C_Set_VL53L0X_Present(unsigned char present, unsigned int distance_mm)
{
    mock_vl53l0x_present = present;
    mock_distance_mm = distance_mm;
}

void Mock_I2C_Set_VL53L0X_Ready(unsigned char ready)
{
    mock_vl53l0x_ready = ready;
}

void Mock_I2C_Set_Flow_Bridge(unsigned char present, int dx, int dy)
{
    mock_flow_present = present;
    mock_flow_dx = dx;
    mock_flow_dy = dy;
}

void Mock_I2C_Set_Flow_Health(unsigned char squal, unsigned char health_flags, unsigned int shutter)
{
    mock_flow_squal = squal;
    mock_flow_health = health_flags;
    mock_flow_shutter = shutter;
}

unsigned char I2C_Start(void)
{
    expect_addr = 1;
    read_byte_idx = 0;
    return TRUE;
}

void I2C_Stop(void)
{
    expect_addr = 1;
    is_read_phase = 0;
    read_byte_idx = 0;
    active_slave_addr = 0;
    has_reg = 0;
}

unsigned char I2C_Write_Byte(unsigned char data)
{
    if (expect_addr)
    {
        expect_addr = 0;
        active_slave_addr = data >> 1;
        is_read_phase = (data & 0x01);
        read_byte_idx = 0;
        if (!is_read_phase)
        {
            has_reg = 0;
        }

        if (active_slave_addr == mock_bno055_addr && mock_bno055_present)
        {
            return TRUE;
        }
        if (active_slave_addr == VL53L0X_I2C_ADDR && mock_vl53l0x_present)
        {
            return TRUE;
        }
        if (active_slave_addr == FLOW_BRIDGE_I2C_ADDR && mock_flow_present)
        {
            return TRUE;
        }
        return FALSE;
    }
    else if (!is_read_phase)
    {
        if (!has_reg)
        {
            active_reg = data;
            has_reg = 1;
        }
        else
        {
            // Data write to active_reg
            if (active_slave_addr == mock_bno055_addr && active_reg == BNO055_OPR_MODE_ADDR)
            {
                mock_bno055_opr_mode = data;
            }
        }
        return TRUE;
    }
    else
    {
        return TRUE;
    }
}

unsigned char I2C_Read_Byte(unsigned char ack)
{
    (void)ack;
    unsigned char val = 0;

    if (active_slave_addr == mock_bno055_addr && mock_bno055_present)
    {
        if (active_reg == BNO055_CHIP_ID_ADDR)
        {
            val = BNO055_CHIP_ID_VAL;
        }
        else if (active_reg == BNO055_OPR_MODE_ADDR)
        {
            val = mock_bno055_opr_mode;
        }
        else if (active_reg >= BNO055_GYR_DATA_Z_LSB_ADDR && active_reg <= BNO055_EULER_H_MSB_ADDR)
        {
            if ((mock_bno055_opr_mode & 0x0F) == BNO055_OPR_MODE_CONFIG)
            {
                // In CONFIG_MODE (0x00), BNO055 Euler/Gyro fusion output registers read 0x00
                val = 0;
            }
            else
            {
                int yaw_raw = mock_yaw_dps << 4;
                unsigned int heading_raw = (unsigned int)(mock_heading_deg << 4);

                switch ((active_reg - BNO055_GYR_DATA_Z_LSB_ADDR) + read_byte_idx)
                {
                    case 0: val = (unsigned char)(yaw_raw & 0xFF); break;
                    case 1: val = (unsigned char)((yaw_raw >> 8) & 0xFF); break;
                    case 2: val = (unsigned char)(heading_raw & 0xFF); break;
                    case 3: val = (unsigned char)((heading_raw >> 8) & 0xFF); break;
                    default: val = 0; break;
                }
            }
        }
        else if (active_reg == BNO055_CALIB_STAT_ADDR)
        {
            val = 0xFF;
        }
    }
    else if (active_slave_addr == VL53L0X_I2C_ADDR && mock_vl53l0x_present)
    {
        if (active_reg == VL53L0X_REG_IDENTIFICATION_MODEL_ID)
        {
            val = VL53L0X_EXPECTED_DEVICE_ID;
        }
        else if (active_reg == 0x91)
        {
            val = mock_vl53l0x_stop_var;
        }
        else if (active_reg == VL53L0X_REG_SYS_RANGE_START)
        {
            val = 0x00; // Start bit cleared -> ready
        }
        else if (active_reg == VL53L0X_REG_RESULT_INTERRUPT_STATUS)
        {
            val = mock_vl53l0x_ready ? 0x07 : 0x00;
        }
        else if (active_reg == VL53L0X_REG_RESULT_RANGE_STATUS)
        {
            val = 0x00;
        }
        else if (active_reg == (VL53L0X_REG_RESULT_RANGE_STATUS + 10))
        {
            if (read_byte_idx == 0)
            {
                val = (unsigned char)((mock_distance_mm >> 8) & 0xFF);
            }
            else
            {
                val = (unsigned char)(mock_distance_mm & 0xFF);
            }
        }
    }
    else if (active_slave_addr == FLOW_BRIDGE_I2C_ADDR && mock_flow_present)
    {
        switch (read_byte_idx)
        {
            case 0: val = (unsigned char)(mock_flow_dx & 0xFF); break;
            case 1: val = (unsigned char)((mock_flow_dx >> 8) & 0xFF); break;
            case 2: val = (unsigned char)(mock_flow_dy & 0xFF); break;
            case 3: val = (unsigned char)((mock_flow_dy >> 8) & 0xFF); break;
            case 4: val = mock_flow_squal; break;
            case 5: val = mock_flow_health; break;
            case 6: val = (unsigned char)(mock_flow_shutter & 0xFF); break;
            case 7: val = (unsigned char)((mock_flow_shutter >> 8) & 0xFF); break;
            default: val = 0; break;
        }
    }

    read_byte_idx++;
    return val;
}
