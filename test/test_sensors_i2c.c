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
#include "Include/functions.h"
#include "Include/bno055.h"
#include "Include/vl53l0x.h"
#include "Include/optical_flow.h"
#include "Include/calibration.h"
#include "test/mocks/mock_i2c.h"
#include <string.h>

extern volatile unsigned int DAC_data;
extern unsigned char left_bridge_dir;
extern unsigned char right_bridge_dir;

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

    // Verify reading telemetry updates heading and yaw rate
    Mock_I2C_Set_BNO055_Present(TRUE, 135, 20);
    ok = BNO055_Read_Motion_Telemetry(&heading, &yaw_rate);
    ASSERT_TRUE(ok);
    ASSERT_EQ(heading, 135);
    ASSERT_EQ(yaw_rate, 20);

    // Simulate brownout reset to CONFIG_MODE (0x00) -> self-heals back to IMU (0x08)
    Mock_I2C_Set_BNO055_Opr_Mode(BNO055_OPR_MODE_CONFIG);
    ok = BNO055_Read_Motion_Telemetry(&heading, &yaw_rate);
    ASSERT_TRUE(ok);
    ASSERT_EQ(bno055_opr_mode, BNO055_OPR_MODE_IMU);
    ASSERT_EQ(Mock_I2C_Get_BNO055_Opr_Mode(), BNO055_OPR_MODE_IMU);
    ASSERT_EQ(heading, 135);
    ASSERT_EQ(yaw_rate, 20);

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
    TEST_CASE("Optical Flow Odometry Delta Parsing, Stationary Gating & Disconnect");

    Mock_I2C_Reset();
    Init_Flow_Sensor();
    ASSERT_TRUE(flow_sensor_present);

    // Activate motors and cruise DAC so optical flow accumulates counts
    left_bridge_dir = 1;
    right_bridge_dir = 1;
    DAC_data = DAC_CRUISE_VALUE;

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

    // Check healthy idle pull-up states (SDA=HIGH, SCL=HIGH)
    I2C_Get_Pin_States(&sda_h, &scl_h);
    ASSERT_EQ(sda_h, 1);
    ASSERT_EQ(scl_h, 1);

    TEST_PASS();
}

void test_flow_8byte_squal_low_qual_fault(void)
{
    TEST_CASE("Optical Flow 8-Byte Low SQUAL (<20) Fault & Formatter");

    char line[11];
    Mock_I2C_Reset();
    Init_Flow_Sensor();
    DAC_data = 1800; left_bridge_dir = MOTOR_DIR_FWD; right_bridge_dir = MOTOR_DIR_FWD;

    // Healthy SQUAL=85, valid SPI
    Mock_I2C_Set_Flow_Bridge(TRUE, 5, 40);
    Mock_I2C_Set_Flow_Health(85, FLOW_HEALTH_FLAG_SPI_OK | FLOW_HEALTH_FLAG_SQUAL, 500);
    ASSERT_TRUE(Flow_Update_Odometry());
    ASSERT_EQ(Flow_Get_Health(), FLOW_HEALTH_OK);
    Flow_Format_Health_Line(line);
    ASSERT_EQ(strncmp(line, "OK  SQ:085", 10), 0);

    // Drop SQUAL to 12 (< FLOW_SQUAL_MIN) -> FLOW_HEALTH_LOW_QUAL
    Mock_I2C_Set_Flow_Health(12, FLOW_HEALTH_FLAG_SPI_OK, 500);
    Flow_Update_Odometry();
    ASSERT_EQ(Flow_Get_Health(), FLOW_HEALTH_LOW_QUAL);
    Flow_Format_Health_Line(line);
    ASSERT_EQ(strncmp(line, "LOW SQ:012", 10), 0);

    TEST_PASS();
}

void test_flow_8byte_spi_err_fault(void)
{
    TEST_CASE("Optical Flow 8-Byte XIAO SPI Hardware Fault Flag");

    char line[11];
    Mock_I2C_Reset();
    Init_Flow_Sensor();
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 0);
    Mock_I2C_Set_Flow_Health(0, 0x00, 0); // Bit 0 (SPI_OK) cleared
    Flow_Update_Odometry();
    ASSERT_EQ(Flow_Get_Health(), FLOW_HEALTH_SPI_ERR);
    Flow_Format_Health_Line(line);
    ASSERT_EQ(strncmp(line, "SPI ERROR ", 10), 0);

    TEST_PASS();
}

void test_flow_linear_stall_detection(void)
{
    TEST_CASE("Optical Flow Linear Drive Stall Detection (Zero Deltas While Driving)");

    char line[11];
    Mock_I2C_Reset();
    Init_Flow_Sensor();
    DAC_data = 1800; // Driving active
    left_bridge_dir = MOTOR_DIR_FWD;
    right_bridge_dir = MOTOR_DIR_FWD;

    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 0);
    Mock_I2C_Set_Flow_Health(90, FLOW_HEALTH_FLAG_SPI_OK | FLOW_HEALTH_FLAG_SQUAL, 400);
    for (int i = 0; i < FLOW_STALL_POLL_LIMIT; i++)
    {
        Flow_Update_Odometry();
    }
    ASSERT_EQ(Flow_Get_Health(), FLOW_HEALTH_STALL);
    Flow_Format_Health_Line(line);
    ASSERT_EQ(strncmp(line, "FLOW STALL", 10), 0);

    // Resume motion -> stall clears automatically
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 50);
    Flow_Update_Odometry();
    ASSERT_EQ(Flow_Get_Health(), FLOW_HEALTH_OK);

    TEST_PASS();
}

void test_flow_spin_exempt_from_linear_stall(void)
{
    TEST_CASE("Optical Flow In-Place Spin Exempt From False Linear Stall");

    Mock_I2C_Reset();
    Init_Flow_Sensor();
    DAC_data = 1800; // Active spin voltage!
    left_bridge_dir = MOTOR_DIR_FWD;
    right_bridge_dir = MOTOR_DIR_REV; // Spinning CW in place -> linear delta ~0 is normal!

    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 0);
    Mock_I2C_Set_Flow_Health(90, FLOW_HEALTH_FLAG_SPI_OK | FLOW_HEALTH_FLAG_SQUAL, 400);
    for (int i = 0; i < FLOW_STALL_POLL_LIMIT + 5; i++)
    {
        Flow_Update_Odometry();
    }
    // Must NEVER false-trip linear stall during in-place pivot!
    ASSERT_EQ(Flow_Get_Health(), FLOW_HEALTH_OK);

    TEST_PASS();
}

void test_flow_stationary_drift_detection(void)
{
    TEST_CASE("Optical Flow Stationary Noise Drift Error Classification");

    char line[11];
    Mock_I2C_Reset();
    Init_Flow_Sensor();
    DAC_data = 2725; left_bridge_dir = MOTOR_DIR_OFF; right_bridge_dir = MOTOR_DIR_OFF;

    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 6); // >3 counts while stopped!
    Mock_I2C_Set_Flow_Health(90, FLOW_HEALTH_FLAG_SPI_OK | FLOW_HEALTH_FLAG_SQUAL, 400);
    Flow_Update_Odometry();
    ASSERT_TRUE(flow_drift_error);
    ASSERT_EQ(Flow_Get_Health(), FLOW_HEALTH_DRIFT);
    Flow_Format_Health_Line(line);
    ASSERT_EQ(strncmp(line, "DRIFT ERR ", 10), 0);

    Flow_Reset_Origin();
    ASSERT_FALSE(flow_drift_error);

    TEST_PASS();
}

void test_flow_accum_to_cm_division_free(void)
{
    TEST_CASE("Optical Flow Accum-To-Cm Signed Division-Free Conversion");

    Init_Vehicle_Calibration();
    car_cal.flow_counts_per_cm = 800;
    ASSERT_EQ(Flow_Accum_To_Cm(0), 0);
    ASSERT_EQ(Flow_Accum_To_Cm(1600), 2);
    ASSERT_EQ(Flow_Accum_To_Cm(-2400), -3);
    ASSERT_EQ(Flow_Accum_To_Cm(12000), 15);

    car_cal.flow_counts_per_cm = 400; // Custom floor scale
    ASSERT_EQ(Flow_Accum_To_Cm(2000), 5);

    TEST_PASS();
}

void test_vl53l0x_non_blocking_async_polling(void)
{
    TEST_CASE("VL53L0X Non-Blocking Async Polling & Cached Value Preservation");

    unsigned char fresh = TRUE;
    Mock_I2C_Reset();
    Mock_I2C_Set_VL53L0X_Present(TRUE, 412);
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    ASSERT_TRUE(Init_VL53L0X());

    // First ready poll returns raw 412mm, new_sample = TRUE
    unsigned int d = VL53L0X_Poll_Distance_mm(&fresh);
    ASSERT_TRUE(fresh);
    ASSERT_EQ(d, 412U);

    // Not ready -> returns immediately with fresh = FALSE and preserves cached 412mm!
    Mock_I2C_Set_VL53L0X_Present(TRUE, 999);
    Mock_I2C_Set_VL53L0X_Ready(FALSE);
    d = VL53L0X_Poll_Distance_mm(&fresh);
    ASSERT_FALSE(fresh);
    ASSERT_EQ(d, 412U);

    // Becomes ready -> updates to 999mm
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    d = VL53L0X_Poll_Distance_mm(&fresh);
    ASSERT_TRUE(fresh);
    ASSERT_EQ(d, 999U);

    TEST_PASS();
}

void test_vl53l0x_out_of_range_and_disconnect_async(void)
{
    TEST_CASE("VL53L0X Async Out-Of-Range (8190mm) & Disconnect Fault");

    unsigned char fresh = FALSE;
    Mock_I2C_Reset();
    Mock_I2C_Set_VL53L0X_Present(TRUE, 8190);
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    ASSERT_TRUE(Init_VL53L0X());

    unsigned int d = VL53L0X_Poll_Distance_mm(&fresh);
    ASSERT_TRUE(fresh);
    ASSERT_EQ(d, 8190U);
    ASSERT_EQ(vl53l0x_range_status, VL53L0X_RANGE_OUT_OF_BOUNDS);

    // Simulate physical unplug
    Mock_I2C_Set_VL53L0X_Present(FALSE, 0);
    d = VL53L0X_Poll_Distance_mm(&fresh);
    ASSERT_FALSE(fresh);
    ASSERT_FALSE(vl53l0x_present);
    ASSERT_EQ(vl53l0x_range_status, VL53L0X_RANGE_HARDWARE_FAIL);

    TEST_PASS();
}

void test_flow_disconnect_health_reporting(void)
{
    TEST_CASE("Optical Flow Disconnect Health & 10-Char Line Format");

    char line[11];
    Mock_I2C_Reset();
    Init_Flow_Sensor();
    ASSERT_TRUE(flow_sensor_present);

    Mock_I2C_Set_Flow_Bridge(FALSE, 0, 0);
    ASSERT_FALSE(Flow_Update_Odometry());
    ASSERT_FALSE(flow_sensor_present);
    ASSERT_EQ(Flow_Get_Health(), FLOW_HEALTH_DISCONN);
    Flow_Format_Health_Line(line);
    ASSERT_EQ(strncmp(line, "NO SENSOR ", 10), 0);

    TEST_PASS();
}

void run_sensors_i2c_tests(void)
{
    TEST_SUITE_START("I2C Sensors (BNO055, VL53L0X, Optical Flow) & Bus Scanner");
    test_bno055_burst_and_self_healing_opr_mode();
    test_bno055_disconnect_safety();
    test_vl53l0x_tof_driver();
    test_optical_flow_odometry();
    test_i2c_bus_scanner_and_pin_states();
    test_flow_8byte_squal_low_qual_fault();
    test_flow_8byte_spi_err_fault();
    test_flow_linear_stall_detection();
    test_flow_spin_exempt_from_linear_stall();
    test_flow_stationary_drift_detection();
    test_flow_accum_to_cm_division_free();
    test_vl53l0x_non_blocking_async_polling();
    test_vl53l0x_out_of_range_and_disconnect_async();
    test_flow_disconnect_health_reporting();
}
