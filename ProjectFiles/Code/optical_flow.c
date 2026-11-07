//==============================================================================
// File Name: optical_flow.c
// Description: Optical Flow driver polling the Seeed Studio XIAO SAMD21 I2C
//              bridge (address 0x30). Accumulates real-time ground-plane (X, Y)
//              displacement, provides origin zeroing, and performs automatic
//              disconnect detection and I2C bus recovery.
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
#include "Include/calibration.h"
#include "Include/optical_flow.h"

unsigned char flow_sensor_present = FALSE;
unsigned char flow_drift_error = FALSE;
int flow_delta_x = 0;
int flow_delta_y = 0;
long flow_accum_x = 0;
long flow_accum_y = 0;

static unsigned int flow_stopped_ticks = 0;
static unsigned char flow_was_moving = FALSE;

extern volatile unsigned int DAC_data;
extern unsigned char right_bridge_dir;
extern unsigned char left_bridge_dir;

//------------------------------------------------------------------------------
// Function: Init_Flow_Sensor
// Description: Configures bit-banged I2C pins and probes the XIAO SAMD21 I2C
//              slave bridge at address 0x30.
//------------------------------------------------------------------------------
unsigned char Init_Flow_Sensor(void)
{
    unsigned char i;
    unsigned char sda_hi = 1;
    unsigned char scl_hi = 1;

    Init_I2C_BitBang();
    I2C_Get_Pin_States(&sda_hi, &scl_hi);
    if (!sda_hi || !scl_hi)
    {
        flow_sensor_present = FALSE;
        return FALSE;
    }

    flow_sensor_present = FALSE;
    flow_accum_x = 0;
    flow_accum_y = 0;
    flow_delta_x = 0;
    flow_delta_y = 0;

    if (!I2C_Start())
    {
        I2C_Stop();
        return FALSE;
    }

    // XIAO SAMD21 bridge (Wire.onRequest) expects a 4-byte Read packet (0x61)
    if (!I2C_Write_Byte((FLOW_BRIDGE_I2C_ADDR << 1) | 0x01))
    {
        I2C_Stop();
        return FALSE;
    }

    for (i = 0; i < 4; i++)
    {
        (void)I2C_Read_Byte((i == 3) ? FALSE : TRUE);
    }
    I2C_Stop();
    __delay_cycles(400);

    I2C_Get_Pin_States(&sda_hi, &scl_hi);
    if (!sda_hi)
    {
        I2C_Bus_Recover();
        return FALSE;
    }

    flow_sensor_present = TRUE;
    return TRUE;
}

//------------------------------------------------------------------------------
// Function: Flow_Sensor_Is_Connected
// Description: Returns TRUE if the XIAO bridge is responding.
//------------------------------------------------------------------------------
unsigned char Flow_Sensor_Is_Connected(void)
{
    return flow_sensor_present;
}

//------------------------------------------------------------------------------
// Function: Flow_Update_Odometry
// Description: Polls the XIAO bridge for the latest delta (dX, dY) packet
//              and integrates into cumulative (flow_accum_x, flow_accum_y).
//              Marks disconnected and recovers bus if NACKed.
//------------------------------------------------------------------------------
unsigned char Flow_Update_Odometry(void)
{
    unsigned char buf[4];
    unsigned char i;
    unsigned char sda_hi = 1;
    unsigned char scl_hi = 1;
    int dx, dy;

    if (!flow_sensor_present)
    {
        return FALSE;
    }

    if (!I2C_Start())
    {
        I2C_Stop();
        flow_sensor_present = FALSE;
        I2C_Bus_Recover();
        return FALSE;
    }

    if (!I2C_Write_Byte((FLOW_BRIDGE_I2C_ADDR << 1) | 0x01))
    {
        I2C_Stop();
        flow_sensor_present = FALSE;
        I2C_Bus_Recover();
        return FALSE;
    }

    for (i = 0; i < 4; i++)
    {
        buf[i] = I2C_Read_Byte((i == 3) ? FALSE : TRUE);
    }
    I2C_Stop();
    __delay_cycles(400);

    I2C_Get_Pin_States(&sda_hi, &scl_hi);
    if (!sda_hi)
    {
        flow_sensor_present = FALSE;
        I2C_Bus_Recover();
        return FALSE;
    }

    dx = (int)(short)((unsigned int)buf[0] | ((unsigned int)buf[1] << 8));
    dy = (int)(short)((unsigned int)buf[2] | ((unsigned int)buf[3] << 8));

    flow_delta_x = dx;
    flow_delta_y = dy;

    // Check if motors are actively driving above safe minimum DAC count (< 2650 means higher voltage)
    unsigned char motors_active = (left_bridge_dir != MOTOR_DIR_OFF || right_bridge_dir != MOTOR_DIR_OFF) && (DAC_data < 2650);

    if (motors_active)
    {
        flow_was_moving = TRUE;
        flow_stopped_ticks = 0;
        flow_drift_error = FALSE;

        flow_accum_x += (long)dx;
        flow_accum_y += (long)dy;
    }
    else
    {
        // Motors stopped: check if there is spurious drift while stationary
        if (dx != 0 || dy != 0)
        {
            // If significant counts arrive while stationary, flag drift error
            if (dx > 3 || dx < -3 || dy > 3 || dy < -3)
            {
                flow_drift_error = TRUE;
            }
        }

        if (flow_was_moving)
        {
            // Accumulate 5ms ticks between odometry updates (~100ms per poll)
            flow_stopped_ticks += DIAG_TOF_POLL_TICKS;
            // 3 seconds = 600 ticks of 5ms (30 polls of 100ms)
            if (flow_stopped_ticks >= 600 && !Is_Calibration_Active())
            {
                flow_accum_x = 0;
                flow_accum_y = 0;
                flow_was_moving = FALSE;
                flow_stopped_ticks = 0;
            }
        }
    }

    return TRUE;
}

//------------------------------------------------------------------------------
// Function: Flow_Reset_Origin
// Description: Resets cumulative ground displacement coordinates to (0, 0).
//------------------------------------------------------------------------------
void Flow_Reset_Origin(void)
{
    flow_accum_x = 0;
    flow_accum_y = 0;
    flow_delta_x = 0;
    flow_delta_y = 0;
}
