//==============================================================================
// File Name: test_serial.c
// Description: Unit test suite for ECE 306 Project 09 ESP32-WROOM IoT and
//              dual-UART communication subsystem:
//              - Baud rate reconfiguration (115,200, 460,800, 9,600)
//              - Circular ring buffer FIFO & capacity protection
//              - PC receive gate (pc_tx_enabled blocks FRAM->PC TX until first
//                PC RX character per Project 9 Step 13)
//              - '^' FRAM command interception (^^, ^F, ^S) & AT passthrough
//              - P5.4 IOT_BOOT=1 & P3.7 IOT_EN reset sequencing + AT server init
//              - SSID (+CWJAP) & split IPv4 (+CIFSR) parsing and 4-line display
//              - +IPD single and multi-command motion execution (^1234F/B/R/L)
//              - 9-DOF BNO055 closed-loop Project 9 turns (^1234R0090 / ^1234L0045)
//==============================================================================

#include "test/test_framework.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/serial.h"
#include "Include/menus.h"
#include "Include/functions.h"
#include "Include/LCD.h"
#include "Include/bno055.h"
#include "Include/calibration.h"
#include "Include/test_modes.h"
#include "test/mocks/mock_i2c.h"
#include <string.h>

extern volatile Cal_State_t cal_state;
extern volatile unsigned int DAC_target;

extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern volatile unsigned char display_changed;
extern volatile unsigned int time_ticks_5ms;
extern unsigned char mock_lcd_is_big_mid;

// Helper to inject a string into UCA0 RX ISR (simulating ESP32 IoT -> MSP430)
static void Inject_UCA0_String(const char *str)
{
    while (*str)
    {
        UCA0RXBUF = (uint16_t)(unsigned char)(*str);
        UCA0IV = 0x02;
        eUSCI_A0_ISR();
        str++;
    }
}

// Helper to inject a string into UCA1 RX ISR (simulating PC USB -> MSP430)
static void Inject_UCA1_String(const char *str)
{
    while (*str)
    {
        UCA1RXBUF = (uint16_t)(unsigned char)(*str);
        UCA1IV = 0x02;
        eUSCI_A1_ISR();
        str++;
    }
}

//------------------------------------------------------------------------------
// Test 1: Dynamic Baud Rate Configuration & Register Prescalers
//------------------------------------------------------------------------------
void test_serial_baud_rate_configuration(void)
{
    TEST_CASE("Serial Baud Rate Dynamic Reconfiguration (115,200 / 460,800 / 9,600)");

    Mock_Reset_All_Registers();
    Init_Serial();

    ASSERT_EQ(current_baud_idx, BAUD_INDEX_115200);
    ASSERT_EQ(UCA0BRW, BAUD_115200_BRW);
    ASSERT_EQ(UCA0MCTLW, BAUD_115200_MCTLW);
    ASSERT_EQ(UCA1BRW, BAUD_115200_BRW);
    ASSERT_EQ(UCA1MCTLW, BAUD_115200_MCTLW);

    ASSERT_TRUE((UCA0IE & UCRXIE) != 0);
    ASSERT_TRUE((UCA1IE & UCRXIE) != 0);
    ASSERT_TRUE((UCA0CTLW0 & UCSWRST) == 0);
    ASSERT_TRUE((UCA1CTLW0 & UCSWRST) == 0);

    // Reconfigure UCA0 only to 9,600 Baud (Project 9 ^S command)
    Set_UCA0_Baud(BAUD_INDEX_9600);
    ASSERT_EQ(current_baud_idx, BAUD_INDEX_9600);
    ASSERT_EQ(UCA0BRW, BAUD_9600_BRW);
    ASSERT_EQ(UCA0MCTLW, BAUD_9600_MCTLW);
    ASSERT_EQ(UCA1BRW, BAUD_115200_BRW); // UCA1 stays at 115,200!

    // Reconfigure both to 460,800 Baud
    Set_Serial_Baud(BAUD_INDEX_460800);
    ASSERT_EQ(current_baud_idx, BAUD_INDEX_460800);
    ASSERT_EQ(UCA0BRW, BAUD_460800_BRW);
    ASSERT_EQ(UCA0MCTLW, BAUD_460800_MCTLW);

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 2: Ring Buffer FIFO, Wrap-Around, and PC Transmit Gate (Step 13)
//------------------------------------------------------------------------------
void test_serial_ring_and_pc_tx_gate(void)
{
    unsigned int i;

    TEST_CASE("Project 9 Step 13: PC Receive Gate (pc_tx_enabled) & Ring Capacity");

    Mock_Reset_All_Registers();
    Init_Serial();

    // Immediately after Init_Serial_UCA1, pc_tx_enabled is TRUE for diagnostic streaming;
    // verify setting pc_tx_enabled = FALSE gates UCA1 until first PC RX byte arrives
    pc_tx_enabled = FALSE;
    ASSERT_FALSE(pc_tx_enabled);

    // Attempting to transmit to PC (UCA1) before PC sends a byte MUST be blocked
    ASSERT_FALSE(Serial_Putc(SERIAL_PORT_UCA1, 'A'));

    // IoT (UCA0) transmission works normally
    ASSERT_TRUE(Serial_Putc(SERIAL_PORT_UCA0, 'A'));

    // Simulate PC sending 1 character -> unlocks pc_tx_enabled!
    Inject_UCA1_String("\r");
    ASSERT_TRUE(pc_tx_enabled);

    // Now UCA1 accepts up to SERIAL_RING_SIZE - 1 (63) queued bytes
    for (i = 0; i < SERIAL_RING_SIZE - 1; i++)
    {
        ASSERT_TRUE(Serial_Putc(SERIAL_PORT_UCA1, (unsigned char)('0' + (i % 10))));
    }

    // 64th byte must be rejected (overflow protection)
    ASSERT_FALSE(Serial_Putc(SERIAL_PORT_UCA1, 'Z'));

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 3: Project 9 '^' FRAM Commands (^^, ^F, ^S) & AT Passthrough
//------------------------------------------------------------------------------
void test_project9_caret_commands_and_passthrough(void)
{
    TEST_CASE("Project 9 Steps 31-42: '^' FRAM Commands (^^, ^F, ^S) & Passthrough");

    Mock_Reset_All_Registers();
    Init_Serial();

    // 1. Send "^^\r\n" from PC -> should unlock PC TX and respond "I'm here\r\n" on UCA1
    //    without changing UCA0 baud or forwarding '^' or '\n' to UCA0
    UCA0TXBUF = 0;
    UCA1TXBUF = 0;
    UCA1IE &= ~UCTXIE;
    UCA1IFG |= UCTXIFG;
    Inject_UCA1_String("^^\r\n");
    Process_Serial_IO();
    ASSERT_TRUE(pc_tx_enabled);
    ASSERT_EQ(UCA0TXBUF, 0);   // '^' and '\r\n' were NOT forwarded to IoT UCA0!
    ASSERT_EQ(UCA1TXBUF, 'I'); // First char of "I'm here\r\n" sent to PC UCA1!

    // 2. Send "^S\r" -> switches UCA0 to 9,600 baud
    Inject_UCA1_String("^S\r");
    Process_Serial_IO();
    ASSERT_EQ(current_baud_idx, BAUD_INDEX_9600);
    ASSERT_EQ(UCA0BRW, BAUD_9600_BRW);

    // 3. Send "^F\r" -> switches UCA0 back to 115,200 baud
    Inject_UCA1_String("^F\r");
    Process_Serial_IO();
    ASSERT_EQ(current_baud_idx, BAUD_INDEX_115200);
    ASSERT_EQ(UCA0BRW, BAUD_115200_BRW);

    // 4. Send normal AT command ("AT\r\n") -> forwarded transparently to UCA0
    UCA0IE &= ~UCTXIE;
    UCA0IFG |= UCTXIFG;
    Inject_UCA1_String("A");
    ASSERT_EQ(UCA0TXBUF, 'A');

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 4: Project 9 ESP32 Hardware Reset, Port Init & AT Server Sequence
//------------------------------------------------------------------------------
void test_project9_esp32_reset_and_at_startup(void)
{
    TEST_CASE("Project 9: P5.4 IOT_BOOT=1, P3.7 IOT_EN Reset & AT Server Init");

    Mock_Reset_All_Registers();
    time_ticks_5ms = 0;
    Init_Ports();
    Init_Serial();

    // Verify P5.4 (IOT_BOOT_CPU) is initialized Output HIGH (1) and P3.7 (IOT_EN) LOW (0)
    ASSERT_TRUE((P5DIR & IOT_BOOT_CPU) != 0);
    ASSERT_TRUE((P5OUT & IOT_BOOT_CPU) != 0);
    ASSERT_TRUE((P3DIR & IOT_EN_CPU) != 0);
    ASSERT_TRUE((P3OUT & IOT_EN_CPU) == 0);
    ASSERT_EQ(iot_fsm_state, IOT_STATE_RESET_LOW);

    // Advance 25 ticks (125ms >= 100ms reset pulse) -> P3.7 IOT_EN goes HIGH
    time_ticks_5ms += IOT_RESET_LOW_TICKS;
    Run_Project_9();
    ASSERT_TRUE((P3OUT & IOT_EN_CPU) != 0);
    ASSERT_TRUE((P2OUT & IOT_RUN_CPU) != 0);
    ASSERT_EQ(iot_fsm_state, IOT_STATE_BOOT_WAIT);
    ASSERT_TRUE((P5OUT & IOT_BOOT_CPU) != 0); // P5.4 never changes!

    // Advance through boot wait and AT command steps
    time_ticks_5ms += IOT_BOOT_WAIT_TICKS;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_SEND_SYSSTORE);

    time_ticks_5ms += 1;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_SET_CWMODE);

    time_ticks_5ms += IOT_AT_STEP_TICKS;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_QUERY_WIFI);

    time_ticks_5ms += IOT_AT_STEP_TICKS;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_WAIT_SCAN);

    // Respond with home AP present in scan + OK -> enters IOT_STATE_JOIN_HOME
    Inject_UCA0_String("+CWLAP:(3,\"groovy wifi\",-55)\r\nOK\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_JOIN_HOME);

    time_ticks_5ms += 40; // 200ms inter-command gap
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_WAIT_HOME);

    // Simulate active connection (IOT_LINK_CPU high) to bypass home join wait
    P3OUT |= IOT_LINK_CPU;
    time_ticks_5ms += 1;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_SEND_CIPMUX);

    time_ticks_5ms += IOT_AT_STEP_TICKS;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_SEND_CIPSERVER);

    time_ticks_5ms += IOT_AT_STEP_TICKS;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_QUERY_SSID);

    time_ticks_5ms += IOT_AT_STEP_TICKS;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_QUERY_IP);

    time_ticks_5ms += IOT_AT_STEP_TICKS;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 5: Project 9 SSID (+CWJAP) & Split IPv4 (+CIFSR) Parsing & LCD Display
//------------------------------------------------------------------------------
void test_project9_ssid_and_ip_parsing(void)
{
    TEST_CASE("Project 9 Step 55: SSID & Split IPv4 Parsing on 4-Line LCD");

    Mock_Reset_All_Registers();
    Init_Menus();
    Init_Serial();
    iot_fsm_state = IOT_STATE_READY;

    // Simulate ESP32 returning +CWJAP:"ncsu" and +CIFSR:STAIP,"10.154.45.88"
    Inject_UCA0_String("+CWJAP:\"ncsu\",\"00:11:22:33:44:55\",6,-45\r\n");
    Process_Serial_IO();
    Inject_UCA0_String("+CIFSR:STAIP,\"10.154.45.88\"\r\n");
    Process_Serial_IO();

    // Verify IOT_LINK_CPU LED lit and strings centered in 10-char buffers
    ASSERT_TRUE((P3OUT & IOT_LINK_CPU) != 0);
    Project9_Process_Display();

    ASSERT_EQ(mock_lcd_is_big_mid, 0); // 4-line mode active
    ASSERT_EQ(strcmp(display_line[LINE_1], "   ncsu   "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_2], "IP Address"), 0);
    ASSERT_EQ(strcmp(display_line[LINE_3], "  10.154  "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_4], "  45.88   "), 0);

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 6: Project 9 +IPD Single & Multi-Command Execution (^1234F/B/R/L)
//------------------------------------------------------------------------------
void test_project9_ipd_motion_commands(void)
{
    TEST_CASE("Project 9 Step 65: +IPD Single & Multi-Command Queue Execution");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Mock_I2C_Set_BNO055_Present(FALSE, 0, 0);
    bno055_present = FALSE; // Test timed open-loop fallback cleanly
    bat_voltage_hundredths = 0;
    time_ticks_5ms = 100;
    Init_Menus();
    Init_Motors_PWM();
    Init_Vehicle_Calibration();
    Init_Serial();
    iot_fsm_state = IOT_STATE_READY;

    // Inject a multi-command packet: Forward 2s (^1234F0002) + Right 90 (^1234R0090)
    Inject_UCA0_String("+IPD,0,20:^1234F0002^1234R0090\r\n");
    Process_Serial_IO();

    // Both commands must be queued
    ASSERT_EQ(iot_cmd_queue_count, 2);

    // Step 1: Run_Project_9 dequeues ^1234F0002 (2.0s = 400 ticks), starts forward
    time_ticks_5ms += 1;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    ASSERT_EQ(iot_cmd_queue_count, 1);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0);
    ASSERT_TRUE(RIGHT_FORWARD_SPEED > 0);

    Project9_Process_Display();
    ASSERT_EQ(mock_lcd_is_big_mid, 1); // lcd_BIG_mid() active during command!
    ASSERT_EQ(strcmp(display_line[LINE_2], "  F 0002  "), 0);

    // Advance 400 ticks (2.0s) -> finishes F0002 and immediately starts R0090!
    // Right motor reverses from FWD -> REV, so motors.c enforces a 5-tick (25ms)
    // all-FETs-OFF dead-time before applying RIGHT_REVERSE_SPEED.
    time_ticks_5ms += 400;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    ASSERT_EQ(iot_cmd_queue_count, 0);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0);
    ASSERT_EQ(RIGHT_REVERSE_SPEED, WHEEL_OFF); // In 25ms reversal dead-time!

    // Advance 5 ticks (25ms dead-time expires) -> Right motor engages reverse!
    time_ticks_5ms += P7_DEADTIME_TICKS;
    Run_Project_9();
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0);
    ASSERT_TRUE(RIGHT_REVERSE_SPEED > 0);

    Project9_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_2], "  R 0090  "), 0);

    // Advance remaining ticks -> stops motors and returns to READY
    time_ticks_5ms += (IOT_TURN_90_TICKS - P7_DEADTIME_TICKS);
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(RIGHT_REVERSE_SPEED, WHEEL_OFF);

    // Test Backward 1s (^1234B0001) and Emergency Stop (^1234S0000)
    Inject_UCA0_String("+IPD,0,10:^1234B0001\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    ASSERT_TRUE(LEFT_REVERSE_SPEED > 0);
    ASSERT_TRUE(RIGHT_REVERSE_SPEED > 0);

    // Send emergency stop mid-maneuver
    Inject_UCA0_String("+IPD,0,10:^1234S0000\r\n");
    Process_Serial_IO();
    ASSERT_EQ(LEFT_REVERSE_SPEED, WHEEL_OFF);
    ASSERT_EQ(RIGHT_REVERSE_SPEED, WHEEL_OFF);

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 7: Project 9 Closed-Loop 9-DOF IMU Turn Execution (^1234R0090 / ^1234L0045)
//------------------------------------------------------------------------------
void test_project9_imu_governed_turns(void)
{
    TEST_CASE("Project 9: 9-DOF BNO055 Closed-Loop Turn Execution (^1234R0090 / L0045)");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Init_BNO055();
    ASSERT_TRUE(bno055_present);
    Mock_I2C_Set_BNO055_Present(TRUE, 10, 0);

    time_ticks_5ms = 200;
    Init_Menus();
    Init_Motors_PWM();
    Init_Vehicle_Calibration();
    Init_Serial();
    iot_fsm_state = IOT_STATE_READY;

    // Send ^1234R0090 starting from heading = 10 deg (target = +90 deg rotation -> 100 deg)
    Inject_UCA0_String("+IPD,0,10:^1234R0090\r\n");
    Process_Serial_IO();

    time_ticks_5ms += 1;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0);
    ASSERT_TRUE(RIGHT_REVERSE_SPEED > 0);

    // Even if we advance past IOT_TURN_90_TICKS (150 ticks), the turn keeps spinning
    // because the 9-DOF IMU shows the car is only at 50 deg (40 deg rotated < 90 deg)!
    Mock_I2C_Set_BNO055_Present(TRUE, 50, 15);
    time_ticks_5ms += 200;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0);

    // Once BNO055 reports heading reaches 99 deg (within TURN_SETTLE_TOL_DEG of +90 delta),
    // Cal_Turn_Step applies counter-torque snub (2 ticks for 5 dps) + settle (20 ticks)
    // and re-checks error before completing cleanly!
    Mock_I2C_Set_BNO055_Present(TRUE, 99, 5);
    for (int i = 0; i < 30 && iot_fsm_state == IOT_STATE_EXECUTING_CMD; i++)
    {
        time_ticks_5ms += 1;
        Run_Project_9();
    }
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(RIGHT_REVERSE_SPEED, WHEEL_OFF);

    TEST_PASS();
}

void test_project9_turn_overshoot_self_correction(void)
{
    TEST_CASE("Project 9 Turn Overshoot Active Micro-Correction Back to Target (#1)");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Init_BNO055();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    time_ticks_5ms = 200;
    Init_Menus();
    Init_Motors_PWM();
    Init_Vehicle_Calibration();
    Init_Serial();
    iot_fsm_state = IOT_STATE_READY;

    // Command +90 CW turn (target = 90 deg)
    Inject_UCA0_String("+IPD,0,10:^1234R0090\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);

    // Hit 90 deg with fast yaw_rate -> enters SNUB (4 ticks)
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 60);
    time_ticks_5ms += 1; Run_Project_9();

    // Momentum carries chassis to 98 deg (8 deg CW overshoot)!
    Mock_I2C_Set_BNO055_Present(TRUE, 98, 0);
    for (int i = 0; i < 4 + TURN_SETTLE_TICKS; i++)
    {
        time_ticks_5ms += 1;
        Run_Project_9();
    }
    // Must STILL be EXECUTING_CMD because 98 is outside +/-2 deg deadband -> enters CORRECT CCW!
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    ASSERT_EQ(DAC_target, Cal_Get_Speed_DAC(SPEED_TIER_CRAWL));
    ASSERT_TRUE(LEFT_REVERSE_SPEED > 0 || RIGHT_FORWARD_SPEED > 0); // Spinning CCW back toward 90!

    // Car crawls back to 90 deg and settles
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 0);
    for (int i = 0; i < 30 && iot_fsm_state == IOT_STATE_EXECUTING_CMD; i++)
    {
        time_ticks_5ms += 1;
        Run_Project_9();
    }
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(RIGHT_REVERSE_SPEED, WHEEL_OFF);

    TEST_PASS();
}

void test_project9_turn_undershoot_self_correction(void)
{
    TEST_CASE("Project 9 Turn Undershoot Micro-Correction Finishing to Target (#1)");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Init_BNO055();
    Mock_I2C_Set_BNO055_Present(TRUE, 10, 0); // Start 10 -> CCW 90 -> target 280 deg
    time_ticks_5ms = 200;
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Serial();
    iot_fsm_state = IOT_STATE_READY;

    Inject_UCA0_String("+IPD,0,10:^1234L0090\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();

    // Reaches 282 (within lead window at 70 dps -> snubs), but stops short at 286 (-6 deg undershoot)
    Mock_I2C_Set_BNO055_Present(TRUE, 282, -70);
    time_ticks_5ms += 1; Run_Project_9();
    Mock_I2C_Set_BNO055_Present(TRUE, 286, 0);
    for (int i = 0; i < 4 + TURN_SETTLE_TICKS; i++)
    {
        time_ticks_5ms += 1; Run_Project_9();
    }
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD); // Must re-correct CCW from 286 -> 280!

    Mock_I2C_Set_BNO055_Present(TRUE, 280, 0);
    for (int i = 0; i < 30 && iot_fsm_state == IOT_STATE_EXECUTING_CMD; i++)
    {
        time_ticks_5ms += 1; Run_Project_9();
    }
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);

    TEST_PASS();
}

void test_project9_180_deg_wraparound_turn(void)
{
    TEST_CASE("Project 9 180-Deg Turn Across 350->170 Wraparound Boundary");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Init_BNO055();
    Mock_I2C_Set_BNO055_Present(TRUE, 350, 0);
    time_ticks_5ms = 200;
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Serial();
    iot_fsm_state = IOT_STATE_READY;

    Inject_UCA0_String("+IPD,0,10:^1234R0180\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);

    // Mid-rotation past 360 wraparound (now at 90 deg -> 100 deg rotated, 80 left)
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 20);
    time_ticks_5ms += 1; Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);

    // Arrives at target 170 deg
    Mock_I2C_Set_BNO055_Present(TRUE, 170, 0);
    for (int i = 0; i < 30 && iot_fsm_state == IOT_STATE_EXECUTING_CMD; i++)
    {
        time_ticks_5ms += 1; Run_Project_9();
    }
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);

    TEST_PASS();
}

void test_project9_9dof_straight_lock_forward_and_reverse(void)
{
    TEST_CASE("Project 9 Closed-Loop 9-DOF Straight Lock on ^1234F & ^1234B (#12)");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Init_BNO055();
    Mock_I2C_Set_BNO055_Present(TRUE, 100, 0);
    time_ticks_5ms = 300;
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Serial();
    car_cal.trim_med_left = 0; car_cal.trim_med_right = 0;
    iot_fsm_state = IOT_STATE_READY;

    // Forward lock at 100 deg; drift +12 deg right (112) -> Left slows to steer back CCW
    Inject_UCA0_String("+IPD,0,10:^1234F0002\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    Mock_I2C_Set_BNO055_Present(TRUE, 112, 0);
    time_ticks_5ms += 1; Run_Project_9();
    ASSERT_TRUE(LEFT_FORWARD_SPEED < RIGHT_FORWARD_SPEED);

    // Emergency stop then Reverse lock at 100 deg; drift +12 deg -> reverse differential flips!
    Inject_UCA0_String("+IPD,0,10:^1234S0000\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 10;
    Mock_I2C_Set_BNO055_Present(TRUE, 100, 0);
    Inject_UCA0_String("+IPD,0,10:^1234B0002\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    Mock_I2C_Set_BNO055_Present(TRUE, 112, 0);
    time_ticks_5ms += 1; Run_Project_9();
    ASSERT_TRUE(LEFT_REVERSE_SPEED > RIGHT_REVERSE_SPEED);

    TEST_PASS();
}

void test_project9_parser_rejects_bad_pin_and_consumes_full_cmd(void)
{
    TEST_CASE("Parser Invalid PIN Rejection & Full 10-Char ^1234C0000 Consumption");

    Mock_Reset_All_Registers();
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Serial();
    Stop_Calibration();
    iot_fsm_state = IOT_STATE_READY;

    // Wrong PIN ignored
    Inject_UCA0_String("+IPD,0,10:^9999F0005\r\n");
    Process_Serial_IO();
    ASSERT_EQ(iot_cmd_queue_count, 0);

    // ^1234C0000 starts calibration and does NOT leave trailing 0000 as forward command!
    Inject_UCA0_String("+IPD,0,10:^1234C0000\r\n");
    Process_Serial_IO();
    ASSERT_TRUE(Is_Calibration_Active());
    ASSERT_EQ(iot_cmd_queue_count, 0);
    Stop_Calibration();

    TEST_PASS();
}

void test_project9_wifi_active_in_all_modes_and_disconnect_reconnect(void)
{
    TEST_CASE("Wi-Fi AT Keep-Alive & Disconnect Reconnect Alive in Slalom/Roomba (#11)");

    Mock_Reset_All_Registers();
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Serial();
    current_test_mode = TEST_MODE_PROJECT_9;
    test_mode_running = FALSE;
    Stop_Calibration();
    iot_fsm_state = IOT_STATE_READY;
    P3OUT |= IOT_LINK_CPU;

    // Dial rotated to Mode 9 (Roomba Map)
    ADC_Thumb = 980;
    time_ticks_5ms = 100;
    Run_Selected_Test_Mode();
    ASSERT_EQ(current_test_mode, TEST_MODE_ROOMBA_MAP);

    // ESP32 reports WIFI DISCONNECT while robot is in Mode 9 -> FSM must transition to QUERY_WIFI!
    Inject_UCA0_String("WIFI DISCONNECT\r\n");
    Process_Serial_IO();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_QUERY_WIFI);
    ASSERT_EQ((P3OUT & IOT_LINK_CPU), 0);

    // Advancing ticks in Mode 9 progresses ESP32 AT scan automatically!
    time_ticks_5ms += IOT_AT_STEP_TICKS + 1;
    Run_Selected_Test_Mode();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_WAIT_SCAN);

    TEST_PASS();
}

void test_project9_multi_mixed_queue_with_emergency_preemption(void)
{
    TEST_CASE("Project 9 Mixed 3-Command Queue Preempted Mid-Run by ^1234S0000");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Mock_I2C_Set_BNO055_Present(FALSE, 0, 0);
    bno055_present = FALSE; bat_voltage_hundredths = 0;
    time_ticks_5ms = 100;
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Serial();
    iot_fsm_state = IOT_STATE_READY;

    Inject_UCA0_String("+IPD,0,30:^1234F0001^1234R0001^1234B0001\r\n");
    Process_Serial_IO();
    ASSERT_EQ(iot_cmd_queue_count, 3);

    // Dequeue cmd 1 (^1234F0001 = 200 ticks)
    time_ticks_5ms += 1; Run_Project_9();
    ASSERT_EQ(iot_cmd_queue_count, 2);

    // Advance into cmd 2
    time_ticks_5ms += 200; Run_Project_9();
    ASSERT_EQ(iot_cmd_queue_count, 1);

    // Preempt everything immediately with emergency stop
    Inject_UCA0_String("^1234S0000\r\n");
    Process_Serial_IO();
    ASSERT_EQ(iot_cmd_queue_count, 0);
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(RIGHT_REVERSE_SPEED, WHEEL_OFF);

    TEST_PASS();
}

void Run_Serial_Tests(void)
{
    TEST_SUITE_START("Dual-UART Driver & Project 09 ESP32-WROOM IoT Engine");

    test_serial_baud_rate_configuration();
    test_serial_ring_and_pc_tx_gate();
    test_project9_caret_commands_and_passthrough();
    test_project9_esp32_reset_and_at_startup();
    test_project9_ssid_and_ip_parsing();
    test_project9_ipd_motion_commands();
    test_project9_imu_governed_turns();
    test_project9_turn_overshoot_self_correction();
    test_project9_turn_undershoot_self_correction();
    test_project9_180_deg_wraparound_turn();
    test_project9_9dof_straight_lock_forward_and_reverse();
    test_project9_parser_rejects_bad_pin_and_consumes_full_cmd();
    test_project9_wifi_active_in_all_modes_and_disconnect_reconnect();
    test_project9_multi_mixed_queue_with_emergency_preemption();
}
