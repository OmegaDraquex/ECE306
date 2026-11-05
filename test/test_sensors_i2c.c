//==============================================================================
// File Name: test_sensors_i2c.c
// Description: Unit tests for I2C sensor drivers & self-healing diagnostics:
//              - BNO055 4-byte burst telemetry, 0x28/0x29 auto-address detection,
//                and OPR_MODE=0x08 self-healing after brownout reset to CONFIG
//              - BNO055, VL53L0X, and Optical Flow runtime disconnect detection
//                and hot-plug recovery
//              - I2C_Scan_Bus() address discovery & I2C_Get_Pin_States() health
//==============================================================================

#include "test/test_framework.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/bno055.h"
#include "Include/vl53l0x.h"
#include "Include/optical_flow.h"
#include "test/mocks/mock_i2c.h"

void test_bno055_burst_and_self_healing_opr_mode(void)
{
    TEST_CASE("BNO055 Burst Telemetry, 0x28/0x29 Auto-Addr & OPR_MODE Self-Healing");

    Mock_I2C_Reset();
    Init_BNO055();
    ASSERT_TRUE(bno055_present);
    ASSERT_EQ(bno055_active_addr, BNO055_I2C_ADDR_LO);
    ASSERT_EQ(bno055_opr_mode, BNO055_OPR_MODE_IMU);

    // Inject heading = 270 deg, yaw_rate = -15 dps
    Mock_I2C_Set_BNO055_Present(TRUE, 270, -15);

    int heading = 0;
    int yaw_rate = 0;
    unsigned char ok = BNO055_Read_Motion_Telemetry(&heading, &yaw_rate);

    ASSERT_TRUE(ok);
    ASSERT_EQ(heading, 270);
    ASSERT_EQ(yaw_rate, -15);

    // Simulate BNO055 browning out and resetting into CONFIG_MODE (0x00)
    // (This is the exact failure mode where Chip ID is 0xA0 but Euler reads 0000D!)
    Mock_I2C_Set_BNO055_Opr_Mode(BNO055_OPR_MODE_CONFIG);
    Mock_I2C_Set_BNO055_Present(TRUE, 135, 20);

    ok = BNO055_Read_Motion_Telemetry(&heading, &yaw_rate);
    ASSERT_TRUE(ok);
    // Verify self-healing automatically re-wrote OPR_MODE_IMU (0x08)!
    ASSERT_EQ(Mock_I2C_Get_BNO055_Opr_Mode(), BNO055_OPR_MODE_IMU);
    ASSERT_EQ(bno055_opr_mode, BNO055_OPR_MODE_IMU);
    ASSERT_EQ(heading, 135);
    ASSERT_EQ(yaw_rate, 20);

    // Test automatic detection when BNO055 ADR pin is pulled high (0x29)
    Mock_I2C_Set_VL53L0X_Present(FALSE, 0);
    Mock_I2C_Set_BNO055_Address(BNO055_I2C_ADDR_HI);
    Init_BNO055();
    ASSERT_TRUE(bno055_present);
    ASSERT_EQ(bno055_active_addr, BNO055_I2C_ADDR_HI);

    TEST_PASS();
}

void test_bno055_disconnect_safety(void)
{
    TEST_CASE("BNO055 Runtime Disconnect Detection & Hot-Plug Recovery");

    Mock_I2C_Reset();
    Init_BNO055();
    ASSERT_TRUE(bno055_present);

    // Simulate runtime wire disconnect during telemetry read
    Mock_I2C_Set_BNO055_Present(FALSE, 0, 0);
    int heading = -1, yaw_rate = -1;
    unsigned char ok = BNO055_Read_Motion_Telemetry(&heading, &yaw_rate);

    ASSERT_FALSE(ok);
    ASSERT_FALSE(bno055_present);
    ASSERT_FALSE(BNO055_Is_Connected());

    // Reconnect and verify Init_BNO055 brings it right back online
    Mock_I2C_Set_BNO055_Present(TRUE, 45, 5);
    ASSERT_TRUE(Init_BNO055());
    ASSERT_TRUE(bno055_present);

    TEST_PASS();
}

void test_vl53l0x_tof_driver(void)
{
    TEST_CASE("VL53L0X Time-of-Flight Stop-Variable Preservation & Disconnect");

    Mock_I2C_Reset();
    Init_VL53L0X();
    ASSERT_TRUE(vl53l0x_present);
    ASSERT_EQ(vl53l0x_model_id, VL53L0X_EXPECTED_DEVICE_ID);

    // Inject distance = 420 mm
    Mock_I2C_Set_VL53L0X_Present(TRUE, 420);
    unsigned int dist = VL53L0X_Read_Distance_mm();

    ASSERT_EQ(dist, 420);
    ASSERT_EQ(vl53l0x_last_distance_mm, 420);
    ASSERT_EQ(vl53l0x_range_status, VL53L0X_RANGE_VALID);

    // Runtime disconnect test during VL53L0X_Read_Distance_mm()
    Mock_I2C_Set_VL53L0X_Present(FALSE, 0);
    dist = VL53L0X_Read_Distance_mm();
    ASSERT_EQ(dist, 0);
    ASSERT_FALSE(vl53l0x_present);
    ASSERT_EQ(vl53l0x_range_status, VL53L0X_RANGE_HARDWARE_FAIL);

    TEST_PASS();
}

void test_optical_flow_odometry(void)
{
    TEST_CASE("Optical Flow Odometry Delta Parsing, Origin Zero & Disconnect");

    Mock_I2C_Reset();
    Init_Flow_Sensor();
    ASSERT_TRUE(flow_sensor_present);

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
    ASSERT_EQ(flow_accum_x, -5);
    ASSERT_EQ(flow_accum_y, 5);

    // Test Origin Zeroing
    Flow_Reset_Origin();
    ASSERT_EQ(flow_accum_x, 0);
    ASSERT_EQ(flow_accum_y, 0);

    // Test runtime disconnect clears flow_sensor_present
    Mock_I2C_Set_Flow_Bridge(FALSE, 0, 0);
    ASSERT_FALSE(Flow_Update_Odometry());
    ASSERT_FALSE(flow_sensor_present);

    TEST_PASS();
}

void test_i2c_bus_scanner_and_pin_states(void)
{
    unsigned char addrs[3] = {0, 0, 0};
    unsigned char sda_h = 0, scl_h = 0;

    TEST_CASE("I2C Bus Scanner (0x08..0x77) & Electrical Pin State Diagnostics");

    Mock_I2C_Reset();

    // All 3 sensors present (0x28, 0x29, 0x30)
    unsigned char count = I2C_Scan_Bus(addrs, 3);
    ASSERT_EQ(count, 3);
    ASSERT_EQ(addrs[0], 0x28);
    ASSERT_EQ(addrs[1], 0x29);
    ASSERT_EQ(addrs[2], 0x30);

    // Only BNO055 (0x28) connected (ToF and Flow disconnected)
    Mock_I2C_Set_VL53L0X_Present(FALSE, 0);
    Mock_I2C_Set_Flow_Bridge(FALSE, 0, 0);
    count = I2C_Scan_Bus(addrs, 3);
    ASSERT_EQ(count, 1);
    ASSERT_EQ(addrs[0], 0x28);

    // Test pin state detection when SDA (P2.0) is shorted low vs pulled high
    P2IN |= SLOW_CLK;
    P3IN |= SMCLK;
    I2C_Get_Pin_States(&sda_h, &scl_h);
    ASSERT_EQ(sda_h, 1);
    ASSERT_EQ(scl_h, 1);

    P2IN &= ~SLOW_CLK; // Simulate SDA stuck low
    I2C_Get_Pin_States(&sda_h, &scl_h);
    ASSERT_EQ(sda_h, 0);
    ASSERT_EQ(scl_h, 1);

    TEST_PASS();
}

void run_sensors_i2c_tests(void)
{
    TEST_SUITE_START("I2C Sensor Drivers, Bus Scanner & Self-Healing Diagnostics");
    test_bno055_burst_and_self_healing_opr_mode();
    test_bno055_disconnect_safety();
    test_vl53l0x_tof_driver();
    test_optical_flow_odometry();
    test_i2c_bus_scanner_and_pin_states();
}
