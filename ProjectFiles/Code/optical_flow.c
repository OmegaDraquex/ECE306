//==============================================================================
// File Name: optical_flow.c
// Description: Optical Flow driver polling the Seeed Studio XIAO SAMD21 I2C
//              bridge (address 0x30). Accumulates real-time ground-plane (X, Y)
//              displacement, evaluates composite PMW3901 health (SPI check,
//              SQUAL surface quality, idle drift, linear-motion stall), and
//              performs automatic disconnect detection and I2C bus recovery.
//
// Author: Anthony Bianchi
// Date: November 2026
// Built with: Code Composer Studio v12+
//==============================================================================

#include "msp430.h"
#include <string.h>
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/functions.h"
#include "Include/sensor.h"
#include "Include/bno055.h"
#include "Include/calibration.h"
#include "Include/optical_flow.h"

unsigned char flow_sensor_present = FALSE;
unsigned char flow_drift_error    = FALSE;
int           flow_delta_x        = 0;
int           flow_delta_y        = 0;
long          flow_accum_x        = 0;
long          flow_accum_y        = 0;
unsigned char flow_squal          = 0;
unsigned char flow_health_flags   = 0;
unsigned int  flow_shutter        = 0;
Flow_Health_t flow_health_state   = FLOW_HEALTH_DISCONN;

static unsigned int  flow_stopped_ticks = 0;
static unsigned char flow_was_moving    = FALSE;
static unsigned char flow_stall_polls   = 0;

extern volatile unsigned int DAC_data;
extern unsigned char right_bridge_dir;
extern unsigned char left_bridge_dir;

// Helper: marks bridge offline and triggers I2C bus recovery
static void Flow_Handle_Disconnect(void)
{
    flow_sensor_present = FALSE;
    flow_health_state   = FLOW_HEALTH_DISCONN;
    flow_squal          = 0;
    flow_health_flags   = 0;
    I2C_Bus_Recover();
}

//------------------------------------------------------------------------------
// Function: Init_Flow_Sensor
// Description: Configures bit-banged I2C pins and probes the XIAO SAMD21 I2C
//              slave bridge at address 0x30 using the 8-byte health packet.
//------------------------------------------------------------------------------
unsigned char Init_Flow_Sensor(void)
{
    unsigned char buf[FLOW_BRIDGE_PACKET_LEN];
    unsigned char i;
    unsigned char sda_hi = 1;
    unsigned char scl_hi = 1;

    Init_I2C_BitBang();
    I2C_Get_Pin_States(&sda_hi, &scl_hi);
    if (!sda_hi || !scl_hi)
    {
        flow_sensor_present = FALSE;
        flow_health_state   = FLOW_HEALTH_DISCONN;
        return FALSE;
    }

    flow_sensor_present = FALSE;
    flow_accum_x        = 0;
    flow_accum_y        = 0;
    flow_delta_x        = 0;
    flow_delta_y        = 0;
    flow_stall_polls    = 0;
    flow_drift_error    = FALSE;
    flow_stopped_ticks  = 0;
    flow_was_moving     = FALSE;

    if (!I2C_Start())
    {
        I2C_Stop();
        flow_health_state = FLOW_HEALTH_DISCONN;
        return FALSE;
    }

    if (!I2C_Write_Byte((FLOW_BRIDGE_I2C_ADDR << 1) | 0x01))
    {
        I2C_Stop();
        flow_health_state = FLOW_HEALTH_DISCONN;
        return FALSE;
    }

    for (i = 0; i < FLOW_BRIDGE_PACKET_LEN; i++)
    {
        buf[i] = I2C_Read_Byte((i == (FLOW_BRIDGE_PACKET_LEN - 1)) ? FALSE : TRUE);
    }
    I2C_Stop();
    __delay_cycles(400);

    I2C_Get_Pin_States(&sda_hi, &scl_hi);
    if (!sda_hi)
    {
        Flow_Handle_Disconnect();
        return FALSE;
    }

    flow_squal          = buf[4];
    flow_health_flags   = buf[5];
    flow_shutter        = (unsigned int)buf[6] | ((unsigned int)buf[7] << 8);
    flow_sensor_present = TRUE;

    if (!(flow_health_flags & FLOW_HEALTH_FLAG_SPI_OK))
    {
        flow_health_state = FLOW_HEALTH_SPI_ERR;
    }
    else if (flow_squal < FLOW_SQUAL_MIN)
    {
        flow_health_state = FLOW_HEALTH_LOW_QUAL;
    }
    else
    {
        flow_health_state = FLOW_HEALTH_OK;
    }
    return TRUE;
}

//------------------------------------------------------------------------------
// Function: Flow_Sensor_Is_Connected
// Description: Returns TRUE if the XIAO bridge is responding over I2C.
//------------------------------------------------------------------------------
unsigned char Flow_Sensor_Is_Connected(void)
{
    return flow_sensor_present;
}

//------------------------------------------------------------------------------
// Function: Flow_Update_Odometry
// Description: Polls the XIAO bridge for the latest 8-byte delta & health packet,
//              integrates ground-plane displacement while active, and evaluates
//              composite health (SPI, SQUAL, stationary drift, linear stall).
//------------------------------------------------------------------------------
unsigned char Flow_Update_Odometry(void)
{
    unsigned char buf[FLOW_BRIDGE_PACKET_LEN];
    unsigned char i;
    unsigned char sda_hi = 1;
    unsigned char scl_hi = 1;
    int dx, dy;
    unsigned char motors_active;
    unsigned char linear_drive;

    if (!flow_sensor_present)
    {
        flow_health_state = FLOW_HEALTH_DISCONN;
        return FALSE;
    }

    if (!I2C_Start())
    {
        I2C_Stop();
        Flow_Handle_Disconnect();
        return FALSE;
    }

    if (!I2C_Write_Byte((FLOW_BRIDGE_I2C_ADDR << 1) | 0x01))
    {
        I2C_Stop();
        Flow_Handle_Disconnect();
        return FALSE;
    }

    for (i = 0; i < FLOW_BRIDGE_PACKET_LEN; i++)
    {
        buf[i] = I2C_Read_Byte((i == (FLOW_BRIDGE_PACKET_LEN - 1)) ? FALSE : TRUE);
    }
    I2C_Stop();
    __delay_cycles(400);

    I2C_Get_Pin_States(&sda_hi, &scl_hi);
    if (!sda_hi)
    {
        Flow_Handle_Disconnect();
        return FALSE;
    }

    dx = (int)(short)((unsigned int)buf[0] | ((unsigned int)buf[1] << 8));
    dy = (int)(short)((unsigned int)buf[2] | ((unsigned int)buf[3] << 8));
    flow_squal        = buf[4];
    flow_health_flags = buf[5];
    flow_shutter      = (unsigned int)buf[6] | ((unsigned int)buf[7] << 8);

    flow_delta_x = dx;
    flow_delta_y = dy;

    motors_active = ((left_bridge_dir != MOTOR_DIR_OFF || right_bridge_dir != MOTOR_DIR_OFF) &&
                     (DAC_data < 2650));
    linear_drive  = (motors_active && (left_bridge_dir == right_bridge_dir));

    if (motors_active)
    {
        flow_was_moving    = TRUE;
        flow_stopped_ticks = 0;
        flow_drift_error   = FALSE;

        flow_accum_x += (long)dx;
        flow_accum_y += (long)dy;

        // Only detect stall on linear straight/reverse driving, never on in-place pivots
        if (linear_drive && dx == 0 && dy == 0)
        {
            if (flow_stall_polls < 255)
            {
                flow_stall_polls++;
            }
        }
        else
        {
            flow_stall_polls = 0;
        }
    }
    else
    {
        flow_stall_polls = 0;
        if (dx > 3 || dx < -3 || dy > 3 || dy < -3)
        {
            flow_drift_error = TRUE;
        }
        else
        {
            flow_drift_error = FALSE;
        }

        if (flow_was_moving)
        {
            flow_stopped_ticks += DIAG_TOF_POLL_TICKS;
            if (flow_stopped_ticks >= 600 && !Is_Calibration_Active())
            {
                flow_accum_x       = 0;
                flow_accum_y       = 0;
                flow_was_moving    = FALSE;
                flow_stopped_ticks = 0;
            }
        }
    }

    // Prioritize composite health diagnostics from hardest to softest fault
    if (!(flow_health_flags & FLOW_HEALTH_FLAG_SPI_OK))
    {
        flow_health_state = FLOW_HEALTH_SPI_ERR;
    }
    else if (flow_drift_error)
    {
        flow_health_state = FLOW_HEALTH_DRIFT;
    }
    else if (flow_stall_polls >= FLOW_STALL_POLL_LIMIT)
    {
        flow_health_state = FLOW_HEALTH_STALL;
    }
    else if (flow_squal < FLOW_SQUAL_MIN)
    {
        flow_health_state = FLOW_HEALTH_LOW_QUAL;
    }
    else
    {
        flow_health_state = FLOW_HEALTH_OK;
    }

    return TRUE;
}

//------------------------------------------------------------------------------
// Function: Flow_Reset_Origin
// Description: Resets cumulative ground displacement coordinates and stall state.
//------------------------------------------------------------------------------
void Flow_Reset_Origin(void)
{
    flow_accum_x     = 0;
    flow_accum_y     = 0;
    flow_delta_x     = 0;
    flow_delta_y     = 0;
    flow_stall_polls = 0;
    flow_drift_error = FALSE;
    if (flow_sensor_present && (flow_health_state == FLOW_HEALTH_DRIFT || flow_health_state == FLOW_HEALTH_STALL))
    {
        flow_health_state = FLOW_HEALTH_OK;
    }
}

//------------------------------------------------------------------------------
// Function: Flow_Get_Health
// Description: Returns the latest composite optical flow health classification.
//------------------------------------------------------------------------------
Flow_Health_t Flow_Get_Health(void)
{
    if (!flow_sensor_present)
    {
        return FLOW_HEALTH_DISCONN;
    }
    return flow_health_state;
}

//------------------------------------------------------------------------------
// Function: Flow_Format_Health_Line
// Description: Writes a 10-char (+null) health telemetry banner for LCD display.
//              Uses HEXtoBCD to avoid MSP430 runtime division.
//------------------------------------------------------------------------------
void Flow_Format_Health_Line(char *buf10)
{
    if (!buf10) return;
    switch (Flow_Get_Health())
    {
        case FLOW_HEALTH_DISCONN:  strcpy(buf10, "NO SENSOR "); break;
        case FLOW_HEALTH_SPI_ERR:  strcpy(buf10, "SPI ERROR "); break;
        case FLOW_HEALTH_DRIFT:    strcpy(buf10, "DRIFT ERR "); break;
        case FLOW_HEALTH_STALL:    strcpy(buf10, "FLOW STALL"); break;
        case FLOW_HEALTH_LOW_QUAL:
            HEXtoBCD((int)flow_squal);
            strcpy(buf10, "LOW SQ:000");
            buf10[7] = hundreds;
            buf10[8] = tens;
            buf10[9] = ones;
            break;
        case FLOW_HEALTH_OK:
        default:
            HEXtoBCD((int)flow_squal);
            strcpy(buf10, "OK  SQ:000");
            buf10[7] = hundreds;
            buf10[8] = tens;
            buf10[9] = ones;
            break;
    }
}

//------------------------------------------------------------------------------
// Function: Flow_Accum_To_Cm
// Description: Converts raw cumulative flow counts to signed integer centimeters
//              using car_cal.flow_counts_per_cm without 32-bit runtime division.
//------------------------------------------------------------------------------
int Flow_Accum_To_Cm(long counts)
{
    unsigned int cpc = car_cal.flow_counts_per_cm;
    long rem = (counts < 0) ? -counts : counts;
    int cm = 0;

    if (cpc < 100U)
    {
        cpc = DEFAULT_FLOW_COUNTS_PER_CM;
    }
    while (rem >= (long)cpc)
    {
        rem -= (long)cpc;
        cm++;
    }
    return (counts < 0) ? -cm : cm;
}
