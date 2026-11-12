//==============================================================================
// File Name: mock_i2c.h
// Description: Controllable I2C bus mock allowing test suites to inject
//              simulated slave responses for BNO055, VL53L0X, and Optical Flow.
//==============================================================================

#ifndef MOCK_I2C_H_
#define MOCK_I2C_H_

#ifdef __cplusplus
extern "C" {
#endif

void Mock_I2C_Reset(void);
void Mock_I2C_Set_BNO055_Present(unsigned char present, int heading_deg, int yaw_dps);
void Mock_I2C_Set_BNO055_Address(unsigned char addr_7bit);
void Mock_I2C_Set_BNO055_Opr_Mode(unsigned char opr_mode);
unsigned char Mock_I2C_Get_BNO055_Opr_Mode(void);
void Mock_I2C_Set_VL53L0X_Present(unsigned char present, unsigned int distance_mm);
void Mock_I2C_Set_VL53L0X_Ready(unsigned char ready);
void Mock_I2C_Set_Flow_Bridge(unsigned char present, int dx, int dy);
void Mock_I2C_Set_Flow_Health(unsigned char squal, unsigned char health_flags, unsigned int shutter);

#ifdef __cplusplus
}
#endif

#endif /* MOCK_I2C_H_ */
