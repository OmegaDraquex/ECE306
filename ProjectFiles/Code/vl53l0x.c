//==============================================================================
// File Name: vl53l0x.c
// Description: Compact driver implementation for the STMicroelectronics VL53L0X
//              Time-of-Flight (ToF) rangefinder. Communicates over software
//              bit-banged I2C on:
//              - P2.0: SDA
//              - P3.4: SCL
//              Reads and preserves factory stop_variable (0x91) per ST API, and
//              recovers the bus if a transaction fails.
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
#include "Include/vl53l0x.h"

unsigned char vl53l0x_present          = FALSE;
unsigned char vl53l0x_model_id         = 0x00;
unsigned int vl53l0x_last_distance_mm  = 0;
unsigned char vl53l0x_range_status     = VL53L0X_RANGE_VALID;
static unsigned char vl53l0x_stop_var  = 0x3C;

//------------------------------------------------------------------------------
// Function: VL53L0X_Write_Register
// Description: Writes a single 8-bit value to a VL53L0X register.
//------------------------------------------------------------------------------
unsigned char VL53L0X_Write_Register(unsigned char reg, unsigned char val)
{
    if (!I2C_Start())
    {
        I2C_Stop();
        return FALSE;
    }
    if (!I2C_Write_Byte((VL53L0X_I2C_ADDR << 1) | 0x00))
    {
        I2C_Stop();
        return FALSE;
    }
    if (!I2C_Write_Byte(reg))
    {
        I2C_Stop();
        return FALSE;
    }
    if (!I2C_Write_Byte(val))
    {
        I2C_Stop();
        return FALSE;
    }
    I2C_Stop();
    __delay_cycles(400);
    return TRUE;
}

//------------------------------------------------------------------------------
// Function: VL53L0X_Read_Register
// Description: Reads a single 8-bit value from a VL53L0X register.
//------------------------------------------------------------------------------
unsigned char VL53L0X_Read_Register(unsigned char reg, unsigned char *val)
{
    return VL53L0X_Read_Multi(reg, val, 1);
}

//------------------------------------------------------------------------------
// Function: VL53L0X_Read_Multi
// Description: Reads multiple consecutive bytes from the VL53L0X.
//------------------------------------------------------------------------------
unsigned char VL53L0X_Read_Multi(unsigned char reg, unsigned char *buf, unsigned char count)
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
    if (!I2C_Write_Byte((VL53L0X_I2C_ADDR << 1) | 0x00))
    {
        I2C_Stop();
        return FALSE;
    }
    if (!I2C_Write_Byte(reg))
    {
        I2C_Stop();
        return FALSE;
    }

    I2C_Stop();
    __delay_cycles(400);

    if (!I2C_Start())
    {
        I2C_Stop();
        I2C_Bus_Recover();
        return FALSE;
    }
    if (!I2C_Write_Byte((VL53L0X_I2C_ADDR << 1) | 0x01))
    {
        I2C_Stop();
        return FALSE;
    }

    for (i = 0; i < count; i++)
    {
        buf[i] = I2C_Read_Byte((i == (count - 1)) ? FALSE : TRUE);
    }
    I2C_Stop();
    __delay_cycles(400);

    I2C_Get_Pin_States(&sda_hi, &scl_hi);
    if (!sda_hi)
    {
        I2C_Bus_Recover();
        return FALSE;
    }
    return TRUE;
}

//------------------------------------------------------------------------------
// Helper: VL53L0X_PerformSingleRefCalibration
// Description: Runs the ST VHV (0x40) or Phase (0x00) reference calibration
//              step so the SPAD array produces valid range measurements instead
//              of the power-on default 1034mm / 8190mm.
//------------------------------------------------------------------------------
static unsigned char VL53L0X_PerformSingleRefCalibration(unsigned char vhv_init_byte)
{
    unsigned int timeout = 500;
    unsigned char stat = 0;

    if (!VL53L0X_Write_Register(VL53L0X_REG_SYS_RANGE_START, (unsigned char)(0x01 | vhv_init_byte)))
    {
        return FALSE;
    }

    while (timeout > 0)
    {
        if (!VL53L0X_Read_Register(VL53L0X_REG_RESULT_INTERRUPT_STATUS, &stat))
        {
            return FALSE;
        }
        if ((stat & 0x07) != 0)
        {
            break;
        }
        __delay_cycles(800);
        timeout--;
    }

    VL53L0X_Write_Register(VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
    VL53L0X_Write_Register(VL53L0X_REG_SYS_RANGE_START, 0x00);
    return (timeout > 0) ? TRUE : FALSE;
}

//------------------------------------------------------------------------------
// Function: Init_VL53L0X
// Description: Probes for the VL53L0X sensor at 0x29, reads factory stop_variable
//              from register 0x91, performs VHV + Phase reference calibration,
//              and configures single-shot ranging.
//------------------------------------------------------------------------------
unsigned char Init_VL53L0X(void)
{
    unsigned char model_id = 0x00;
    unsigned char retry;

    Init_I2C_BitBang();

    vl53l0x_present = FALSE;
    vl53l0x_model_id = 0x00;
    vl53l0x_last_distance_mm = 0;

    for (retry = 0; retry < 3; retry++)
    {
        if (VL53L0X_Read_Register(VL53L0X_REG_IDENTIFICATION_MODEL_ID, &model_id))
        {
            vl53l0x_model_id = model_id;
            if (model_id == VL53L0X_EXPECTED_DEVICE_ID)
            {
                break;
            }
        }
        I2C_Bus_Recover();
        __delay_cycles(40000);
    }

    if (model_id != VL53L0X_EXPECTED_DEVICE_ID)
    {
        vl53l0x_present = FALSE;
        return FALSE;
    }

    // Configure 2V8 power mode pad
    VL53L0X_Write_Register(VL53L0X_REG_VHV_CONFIG_PAD_SCL_SDA__EXTSUP_HV, 0x01);

    // ST DataInit & StaticInit sequence: read stop_variable from 0x91
    VL53L0X_Write_Register(0x88, 0x00);
    VL53L0X_Write_Register(0x80, 0x01);
    VL53L0X_Write_Register(0xFF, 0x01);
    VL53L0X_Write_Register(0x00, 0x00);
    if (!VL53L0X_Read_Register(0x91, &vl53l0x_stop_var))
    {
        vl53l0x_stop_var = 0x3C;
    }
    VL53L0X_Write_Register(0x00, 0x01);
    VL53L0X_Write_Register(0xFF, 0x00);
    VL53L0X_Write_Register(0x80, 0x00);

    // Set interrupt config to new sample ready
    VL53L0X_Write_Register(VL53L0X_REG_SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04);
    VL53L0X_Write_Register(VL53L0X_REG_GPIO_HV_MUX_ACTIVE_HIGH, 0x01);
    VL53L0X_Write_Register(VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);

    // Perform ST VHV (0x01) and Phase (0x02) single reference calibrations
    VL53L0X_Write_Register(VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, 0x01);
    (void)VL53L0X_PerformSingleRefCalibration(0x40);
    VL53L0X_Write_Register(VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, 0x02);
    (void)VL53L0X_PerformSingleRefCalibration(0x00);

    // Restore full sequence steps: enable DSS, Pre-range, Final range
    VL53L0X_Write_Register(VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, 0xE8);

    vl53l0x_present = TRUE;
    // Kick initial non-blocking range cycle so first sample is ready without blocking
    (void)VL53L0X_Start_Range_Async();
    return TRUE;
}

//------------------------------------------------------------------------------
// Function: VL53L0X_Is_Connected
// Description: Returns TRUE if the VL53L0X is currently connected and responding.
//------------------------------------------------------------------------------
unsigned char VL53L0X_Is_Connected(void)
{
    return vl53l0x_present;
}

unsigned char vl53l0x_range_pending = FALSE;
static unsigned char vl53l0x_pending_polls = 0;

//------------------------------------------------------------------------------
// Function: VL53L0X_Start_Range_Async
// Description: Triggers a single-shot ToF measurement using the preserved
//              stop_variable and returns immediately without busy-waiting.
//------------------------------------------------------------------------------
unsigned char VL53L0X_Start_Range_Async(void)
{
    if (!vl53l0x_present)
    {
        vl53l0x_range_pending = FALSE;
        return FALSE;
    }

    if (!VL53L0X_Write_Register(0x80, 0x01) ||
        !VL53L0X_Write_Register(0xFF, 0x01) ||
        !VL53L0X_Write_Register(0x00, 0x00) ||
        !VL53L0X_Write_Register(0x91, vl53l0x_stop_var) ||
        !VL53L0X_Write_Register(0x00, 0x01) ||
        !VL53L0X_Write_Register(0xFF, 0x00) ||
        !VL53L0X_Write_Register(0x80, 0x00) ||
        !VL53L0X_Write_Register(VL53L0X_REG_SYS_RANGE_START, 0x01))
    {
        vl53l0x_present = FALSE;
        vl53l0x_range_pending = FALSE;
        vl53l0x_range_status = VL53L0X_RANGE_HARDWARE_FAIL;
        I2C_Bus_Recover();
        return FALSE;
    }

    vl53l0x_range_pending = TRUE;
    vl53l0x_pending_polls = 0;
    return TRUE;
}

//------------------------------------------------------------------------------
// Function: VL53L0X_Poll_Distance_mm
// Description: Non-blocking range check. Starts a range cycle if none pending,
//              reads interrupt status once without blocking, and when ready
//              latches distance + automatically kicks the next measurement.
//------------------------------------------------------------------------------
unsigned int VL53L0X_Poll_Distance_mm(unsigned char *new_sample)
{
    unsigned char buf[2];
    unsigned int raw_dist;
    unsigned char stat = 0;

    if (new_sample) *new_sample = FALSE;
    if (!vl53l0x_present)
    {
        vl53l0x_range_pending = FALSE;
        return 0;
    }

    if (!vl53l0x_range_pending)
    {
        if (!VL53L0X_Start_Range_Async())
        {
            return 0;
        }
    }

    if (!VL53L0X_Read_Register(VL53L0X_REG_RESULT_INTERRUPT_STATUS, &stat))
    {
        vl53l0x_present = FALSE;
        vl53l0x_range_pending = FALSE;
        vl53l0x_range_status = VL53L0X_RANGE_HARDWARE_FAIL;
        I2C_Bus_Recover();
        return 0;
    }

    if ((stat & 0x07) == 0)
    {
        // Measurement still in flight (~30ms): return cached value non-blockingly
        if (++vl53l0x_pending_polls >= 15)
        {
            vl53l0x_range_pending = FALSE;
            vl53l0x_pending_polls = 0;
        }
        return vl53l0x_last_distance_mm;
    }

    if (VL53L0X_Read_Multi(0x1E, buf, 2))
    {
        raw_dist = ((unsigned int)buf[0] << 8) | buf[1];
        VL53L0X_Write_Register(VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
        vl53l0x_range_pending = FALSE;
        vl53l0x_pending_polls = 0;

        if (raw_dist > 2000)
        {
            vl53l0x_range_status = VL53L0X_RANGE_OUT_OF_BOUNDS;
            vl53l0x_last_distance_mm = 8190;
        }
        else if (raw_dist < 20)
        {
            vl53l0x_range_status = VL53L0X_RANGE_OUT_OF_BOUNDS;
            vl53l0x_last_distance_mm = raw_dist;
        }
        else
        {
            vl53l0x_range_status = VL53L0X_RANGE_VALID;
            vl53l0x_last_distance_mm = raw_dist;
        }

        if (new_sample) *new_sample = TRUE;
        // Kick next range cycle immediately so subsequent poll is ready on time
        (void)VL53L0X_Start_Range_Async();
        return vl53l0x_last_distance_mm;
    }

    vl53l0x_present = FALSE;
    vl53l0x_range_pending = FALSE;
    vl53l0x_range_status = VL53L0X_RANGE_HARDWARE_FAIL;
    I2C_Bus_Recover();
    return 0;
}

//------------------------------------------------------------------------------
// Function: VL53L0X_Read_Distance_mm
// Description: Compatibility wrapper using non-blocking VL53L0X_Poll_Distance_mm
//              so foreground control loops never stall in __delay_cycles.
//------------------------------------------------------------------------------
unsigned int VL53L0X_Read_Distance_mm(void)
{
    return VL53L0X_Poll_Distance_mm(0);
}
