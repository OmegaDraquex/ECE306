//==============================================================================
// File Name: mock_i2c.c
// Description: Controllable I2C bus simulation for host unit testing.
//==============================================================================

#include "Include/macros.h"
#include "Include/bno055.h"
#include "Include/vl53l0x.h"
#include "Include/optical_flow.h"
#include "test/mocks/mock_i2c.h"
#include <string.h>

static unsigned char mock_bno055_present = TRUE;
static int mock_heading_deg = 90;
static int mock_yaw_dps = 0;

static unsigned char mock_vl53l0x_present = TRUE;
static unsigned int mock_distance_mm = 250;

static unsigned char mock_flow_present = TRUE;
static int mock_flow_dx = 15;
static int mock_flow_dy = -8;

static unsigned char expect_addr = 1;
static unsigned char active_slave_addr = 0;
static unsigned char active_reg = 0;
static unsigned char is_read_phase = 0;
static unsigned char read_byte_idx = 0;

void Mock_I2C_Reset(void)
{
    mock_bno055_present = TRUE;
    mock_heading_deg = 90;
    mock_yaw_dps = 0;

    mock_vl53l0x_present = TRUE;
    mock_distance_mm = 250;

    mock_flow_present = TRUE;
    mock_flow_dx = 15;
    mock_flow_dy = -8;

    expect_addr = 1;
    active_slave_addr = 0;
    active_reg = 0;
    is_read_phase = 0;
    read_byte_idx = 0;
}

void Mock_I2C_Set_BNO055_Present(unsigned char present, int heading_deg, int yaw_dps)
{
    mock_bno055_present = present;
    mock_heading_deg = heading_deg;
    mock_yaw_dps = yaw_dps;
}

void Mock_I2C_Set_VL53L0X_Present(unsigned char present, unsigned int distance_mm)
{
    mock_vl53l0x_present = present;
    mock_distance_mm = distance_mm;
}

void Mock_I2C_Set_Flow_Bridge(unsigned char present, int dx, int dy)
{
    mock_flow_present = present;
    mock_flow_dx = dx;
    mock_flow_dy = dy;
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
}

unsigned char I2C_Write_Byte(unsigned char data)
{
    if (expect_addr)
    {
        expect_addr = 0;
        active_slave_addr = data >> 1;
        is_read_phase = (data & 0x01);
        read_byte_idx = 0;

        if (active_slave_addr == BNO055_I2C_ADDR)
        {
            return mock_bno055_present ? TRUE : FALSE;
        }
        else if (active_slave_addr == VL53L0X_I2C_ADDR)
        {
            return mock_vl53l0x_present ? TRUE : FALSE;
        }
        else if (active_slave_addr == FLOW_BRIDGE_I2C_ADDR)
        {
            return mock_flow_present ? TRUE : FALSE;
        }
        return FALSE; // NACK for unhandled address
    }
    else if (!is_read_phase)
    {
        // Register address write
        active_reg = data;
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

    if (active_slave_addr == BNO055_I2C_ADDR)
    {
        if (active_reg == BNO055_CHIP_ID_ADDR)
        {
            val = BNO055_CHIP_ID_VAL;
        }
        else if (active_reg >= BNO055_GYR_DATA_Z_LSB_ADDR && active_reg <= BNO055_EULER_H_MSB_ADDR)
        {
            // Gyro Z (0x18, 0x19), Euler H (0x1A, 0x1B)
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
        else if (active_reg == BNO055_CALIB_STAT_ADDR)
        {
            val = 0xFF; // Full 3/3/3/3 calibration
        }
    }
    else if (active_slave_addr == VL53L0X_I2C_ADDR)
    {
        if (active_reg == VL53L0X_REG_IDENTIFICATION_MODEL_ID)
        {
            val = VL53L0X_EXPECTED_DEVICE_ID;
        }
        else if (active_reg == VL53L0X_REG_RESULT_INTERRUPT_STATUS)
        {
            val = 0x07; // Measurement ready
        }
        else if (active_reg == VL53L0X_REG_RESULT_RANGE_STATUS)
        {
            val = 0x00; // Valid range status
        }
        else if (active_reg == (VL53L0X_REG_RESULT_RANGE_STATUS + 10))
        {
            // Range distance MSB / LSB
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
    else if (active_slave_addr == FLOW_BRIDGE_I2C_ADDR)
    {
        // 4 bytes: dx LSB, dx MSB, dy LSB, dy MSB
        switch (read_byte_idx)
        {
            case 0: val = (unsigned char)(mock_flow_dx & 0xFF); break;
            case 1: val = (unsigned char)((mock_flow_dx >> 8) & 0xFF); break;
            case 2: val = (unsigned char)(mock_flow_dy & 0xFF); break;
            case 3: val = (unsigned char)((mock_flow_dy >> 8) & 0xFF); break;
            default: val = 0; break;
        }
    }

    read_byte_idx++;
    return val;
}
