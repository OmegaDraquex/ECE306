//==============================================================================
// File Name: test_sensors_i2c.c
// Description: Unit tests for I2C sensor drivers (BNO055, VL53L0X, PMW3901 Flow).
//==============================================================================

#include "test/test_framework.h"
#include "Include/macros.h"
#include "Include/bno055.h"
#include "Include/vl53l0x.h"
#include "Include/optical_flow.h"
#include "test/mocks/mock_i2c.h"

void test_bno055_burst_telemetry(void)
{
    TEST_CASE("BNO055 4-Byte Burst Telemetry & Unpacking");

    Mock_I2C_Reset();
    Init_BNO055();
    ASSERT_TRUE(bno055_present);

    // Inject heading = 270 deg, yaw_rate = -15 dps
    Mock_I2C_Set_BNO055_Present(TRUE, 270, -15);

    int heading = 0;
    int yaw_rate = 0;
    unsigned char ok = BNO055_Read_Motion_Telemetry(&heading, &yaw_rate);

    ASSERT_TRUE(ok);
    ASSERT_EQ(heading, 270);
    ASSERT_EQ(yaw_rate, -15);
    ASSERT_EQ(bno055_current_heading, 270);
    ASSERT_EQ(bno055_current_yaw_rate, -15);

    // Boundary: 0 deg and 359 deg
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    BNO055_Read_Motion_Telemetry(&heading, &yaw_rate);
    ASSERT_EQ(heading, 0);
    ASSERT_EQ(yaw_rate, 0);

    Mock_I2C_Set_BNO055_Present(TRUE, 359, 45);
    BNO055_Read_Motion_Telemetry(&heading, &yaw_rate);
    ASSERT_EQ(heading, 359);
    ASSERT_EQ(yaw_rate, 45);

    TEST_PASS();
}

void test_bno055_disconnect_safety(void)
{
    TEST_CASE("BNO055 Disconnect Fallback & Status");

    Mock_I2C_Reset();
    // Simulate disconnected sensor (NACK on I2C address)
    Mock_I2C_Set_BNO055_Present(FALSE, 0, 0);

    Init_BNO055();
    ASSERT_FALSE(bno055_present);
    ASSERT_FALSE(BNO055_Is_Connected());

    int heading = -1, yaw_rate = -1;
    unsigned char ok = BNO055_Read_Motion_Telemetry(&heading, &yaw_rate);
    ASSERT_FALSE(ok);

    TEST_PASS();
}

void test_vl53l0x_tof_driver(void)
{
    TEST_CASE("VL53L0X Time-of-Flight Ranging & Status");

    Mock_I2C_Reset();
    Init_VL53L0X();
    ASSERT_TRUE(vl53l0x_present);
    ASSERT_TRUE(VL53L0X_Is_Connected());

    // Inject distance = 420 mm
    Mock_I2C_Set_VL53L0X_Present(TRUE, 420);
    unsigned int dist = VL53L0X_Read_Distance_mm();

    ASSERT_EQ(dist, 420);
    ASSERT_EQ(vl53l0x_last_distance_mm, 420);
    ASSERT_EQ(vl53l0x_range_status, VL53L0X_RANGE_VALID);

    // Disconnect test
    Mock_I2C_Set_VL53L0X_Present(FALSE, 0);
    Init_VL53L0X();
    ASSERT_FALSE(vl53l0x_present);

    TEST_PASS();
}

void test_optical_flow_odometry(void)
{
    TEST_CASE("Optical Flow Odometry Delta Parsing & Accumulation");

    Mock_I2C_Reset();
    Init_Flow_Sensor();
    ASSERT_TRUE(flow_sensor_present);
    ASSERT_TRUE(Flow_Sensor_Is_Connected());

    // Verify initial reset
    ASSERT_EQ(flow_accum_x, 0);
    ASSERT_EQ(flow_accum_y, 0);

    // Inject positive delta (dX = +25, dY = +10)
    Mock_I2C_Set_Flow_Bridge(TRUE, 25, 10);
    unsigned char ok = Flow_Update_Odometry();
    ASSERT_TRUE(ok);
    ASSERT_EQ(flow_delta_x, 25);
    ASSERT_EQ(flow_delta_y, 10);
    ASSERT_EQ(flow_accum_x, 25);
    ASSERT_EQ(flow_accum_y, 10);

    // Inject negative delta (dX = -30, dY = -5)
    Mock_I2C_Set_Flow_Bridge(TRUE, -30, -5);
    Flow_Update_Odometry();
    ASSERT_EQ(flow_delta_x, -30);
    ASSERT_EQ(flow_delta_y, -5);
    ASSERT_EQ(flow_accum_x, -5);
    ASSERT_EQ(flow_accum_y, 5);

    // Test Origin Zeroing
    Flow_Reset_Origin();
    ASSERT_EQ(flow_accum_x, 0);
    ASSERT_EQ(flow_accum_y, 0);
    ASSERT_EQ(flow_delta_x, 0);
    ASSERT_EQ(flow_delta_y, 0);

    TEST_PASS();
}

void run_sensors_i2c_tests(void)
{
    TEST_SUITE_START("I2C Sensor Drivers (BNO055, VL53L0X, PMW3901 Flow)");
    test_bno055_burst_telemetry();
    test_bno055_disconnect_safety();
    test_vl53l0x_tof_driver();
    test_optical_flow_odometry();
}
