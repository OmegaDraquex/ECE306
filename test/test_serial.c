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
#include "Include/project10.h"
#include "test/mocks/mock_i2c.h"
#include <string.h>

extern volatile Cal_State_t cal_state;
extern volatile unsigned int DAC_target;
extern unsigned int fram_ir_magic;
extern unsigned char iot_tof_guard_enabled;
extern unsigned int p10_course_secs;
extern unsigned char p10_phase;
extern unsigned char p10_arrived_pad;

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
    ASSERT_EQ(mock_lcd_is_big_mid, 0); // Project 10 keeps 4-line format active!
    ASSERT_EQ(strncmp(display_line[LINE_4], "F0002", 5), 0);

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
    ASSERT_EQ(strncmp(display_line[LINE_4], "R0090", 5), 0);
    ASSERT_EQ(strstr(display_line[LINE_4], "1234"), NULL); // Passcode NEVER shown!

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

    // Hit 90 deg with fast yaw_rate across 100 Hz poll -> enters SNUB (4 ticks)
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 60);
    time_ticks_5ms += 1; Run_Project_9();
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
    UCA0IFG |= UCTXIFG;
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
    UCA0IFG |= UCTXIFG;
    iot_fsm_state = IOT_STATE_READY;

    Inject_UCA0_String("+IPD,0,10:^1234R0180\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);

    // Mid-rotation past 360 wraparound (now at 90 deg -> 100 deg rotated, 80 left) across 100 Hz poll
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 20);
    time_ticks_5ms += 1; Run_Project_9();
    time_ticks_5ms += 1; Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);

    // Arrives at target 170 deg
    Mock_I2C_Set_BNO055_Present(TRUE, 170, 0);
    for (int i = 0; i < 35 && iot_fsm_state == IOT_STATE_EXECUTING_CMD; i++)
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

    // Forward lock at 100 deg; drift +12 deg right (112) across 100 Hz poll -> Left slows
    Inject_UCA0_String("+IPD,0,10:^1234F0002\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    Mock_I2C_Set_BNO055_Present(TRUE, 112, 0);
    time_ticks_5ms += 1; Run_Project_9();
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

    // Dial rotated to 900, Band 0 stays active
    ADC_Thumb = 900;
    time_ticks_5ms = 100;
    Run_Selected_Test_Mode();
    ASSERT_EQ(current_test_mode, TEST_MODE_PROJECT_9);

    // ESP32 reports WIFI DISCONNECT while robot is in Band 4 -> FSM must transition to QUERY_WIFI!
    Inject_UCA0_String("WIFI DISCONNECT\r\n");
    Process_Serial_IO();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_QUERY_WIFI);
    ASSERT_EQ((P3OUT & IOT_LINK_CPU), 0);

    // Advancing ticks in Band 4 progresses ESP32 AT scan automatically!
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
    UCA0IFG |= UCTXIFG;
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

static int Drain_UCA0_TX(char *out, int max_len)
{
    int n = 0;
    while ((UCA0IE & UCTXIE) && n < (max_len - 1))
    {
        out[n++] = (char)UCA0TXBUF;
        UCA0IV = 0x04;
        eUSCI_A0_ISR();
    }
    out[n] = '\0';
    return n;
}

void test_project9_ntfy_push_on_new_ip_and_dedup(void)
{
    TEST_CASE("Demo Day: ntfy.sh HTTP POST on New IP, > Prompt, Dedup & Reconnect");

    char tx[256];
    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    time_ticks_5ms = 100;
    bat_voltage_hundredths = 812;
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Serial();
    UCA0IFG |= UCTXIFG;
    iot_fsm_state = IOT_STATE_READY;

    // Receive valid SSID and IP
    Inject_UCA0_String("+CWJAP:\"ncsu\",\"aa:bb:cc:dd:ee:ff\",1,-50\r\n");
    Inject_UCA0_String("+CIFSR:STAIP,\"10.0.0.191\"\r\n");
    Process_Serial_IO();
    ASSERT_TRUE((P3OUT & IOT_LINK_CPU) != 0);

    // Next tick starts AT+CIPSTART=4,"TCP","ntfy.sh",80
    time_ticks_5ms += 1; Run_Project_9();
    Drain_UCA0_TX(tx, sizeof(tx));
    ASSERT_TRUE(strstr(tx, "AT+CIPSTART=4,\"TCP\",\"ntfy.sh\",80") != NULL);

    // ESP32 connects -> MSP430 sends AT+CIPSEND=4,<len>
    Inject_UCA0_String("4,CONNECT\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    Drain_UCA0_TX(tx, sizeof(tx));
    ASSERT_TRUE(strstr(tx, "AT+CIPSEND=4,") != NULL);

    // ESP32 sends bare '>' prompt without newline -> MSP430 sends HTTP headers
    Inject_UCA0_String(">");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    Drain_UCA0_TX(tx, sizeof(tx));
    ASSERT_TRUE(strstr(tx, "POST /" IOT_NTFY_TOPIC " HTTP/1.1") != NULL);
    ASSERT_TRUE(strstr(tx, "Content-Length:") != NULL);

    // After 3 ticks (15ms), body is sent cleanly without overflowing 128-byte ring
    time_ticks_5ms += 3; Run_Project_9();
    Drain_UCA0_TX(tx, sizeof(tx));
    ASSERT_TRUE(strstr(tx, "ncsu 10.0.0.191:8181 V:8.12V") != NULL);

    // SEND OK closes socket 4 & marks IP as notified
    time_ticks_5ms += 1; Run_Project_9();
    Inject_UCA0_String("SEND OK\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    Drain_UCA0_TX(tx, sizeof(tx));
    ASSERT_TRUE(strstr(tx, "AT+CIPCLOSE=4") != NULL);

    // Duplicate STAIP must NOT re-trigger ntfy.sh
    Inject_UCA0_String("+CIFSR:STAIP,\"10.0.0.191\"\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    ASSERT_EQ(Drain_UCA0_TX(tx, sizeof(tx)), 0);

    // Disconnect clears notified IP -> new IP on reconnect triggers fresh push
    Inject_UCA0_String("WIFI DISCONNECT\r\n");
    Process_Serial_IO();
    iot_fsm_state = IOT_STATE_READY;
    Inject_UCA0_String("+CIFSR:STAIP,\"10.1.2.3\"\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    Drain_UCA0_TX(tx, sizeof(tx));
    ASSERT_TRUE(strstr(tx, "AT+CIPSTART=4,\"TCP\",\"ntfy.sh\",80") != NULL);

    TEST_PASS();
}

void test_project9_ntfy_max_retry_and_0000_suppression(void)
{
    TEST_CASE("Demo Day: ntfy.sh Suppresses 0.0.0.0 & Caps Retries on ERROR");

    char tx[256];
    Mock_Reset_All_Registers();
    time_ticks_5ms = 100;
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Serial();
    UCA0IFG |= UCTXIFG;
    iot_fsm_state = IOT_STATE_READY;

    // 0.0.0.0 must never start ntfy.sh
    Inject_UCA0_String("+CIFSR:STAIP,\"0.0.0.0\"\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    ASSERT_EQ(Drain_UCA0_TX(tx, sizeof(tx)), 0);

    // Real IP with repeated ERRORs stops cleanly after IOT_NTFY_MAX_RETRIES (2 retries = 3 tries)
    Inject_UCA0_String("+CIFSR:STAIP,\"10.0.0.55\"\r\n");
    Process_Serial_IO();
    for (int attempt = 0; attempt <= IOT_NTFY_MAX_RETRIES; attempt++)
    {
        time_ticks_5ms += 1; Run_Project_9();
        Drain_UCA0_TX(tx, sizeof(tx));
        ASSERT_TRUE(strstr(tx, "AT+CIPSTART=4") != NULL);
        Inject_UCA0_String("ERROR\r\n");
        Process_Serial_IO();
        time_ticks_5ms += 1; Run_Project_9();
        Drain_UCA0_TX(tx, sizeof(tx)); // CIPCLOSE=4
    }
    // 4th try must not happen
    time_ticks_5ms += 50; Run_Project_9();
    ASSERT_EQ(Drain_UCA0_TX(tx, sizeof(tx)), 0);
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);

    TEST_PASS();
}

void test_project9_demo_day_dhcp_cifsr_poll_before_rejoin(void)
{
    TEST_CASE("Demo Day: Associated 0.0.0.0 Polls AT+CIFSR 5x Before Re-Joining");

    char tx[256];
    Mock_Reset_All_Registers();
    time_ticks_5ms = 100;
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Serial();
    UCA0IFG |= UCTXIFG;
    iot_fsm_state = IOT_STATE_READY;

    Inject_UCA0_String("WIFI CONNECTED\r\n");
    Inject_UCA0_String("+CIFSR:STAIP,\"0.0.0.0\"\r\n");
    Process_Serial_IO();
    ASSERT_EQ((P3OUT & IOT_LINK_CPU), 0);

    // Polls AT+CIFSR every 2.0s (400 ticks) up to IOT_DHCP_MAX_POLLS (5) without dropping to QUERY_WIFI
    for (int p = 0; p < IOT_DHCP_MAX_POLLS; p++)
    {
        time_ticks_5ms += IOT_DHCP_POLL_INTERVAL;
        Run_Project_9();
        Drain_UCA0_TX(tx, sizeof(tx));
        ASSERT_TRUE(strstr(tx, "AT+CIFSR\r\n") != NULL);
        ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);
    }

    // After 5 DHCP polls exhausted + backoff -> transitions to IOT_STATE_QUERY_WIFI
    time_ticks_5ms += 1600;
    Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_QUERY_WIFI);

    TEST_PASS();
}

void test_project9_rc_controller_fb_refresh_without_queue_lag(void)
{
    TEST_CASE("RC Controller: Repeated ^1234F0035 Refreshes Timer Without Queue Lag");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    Init_BNO055();
    time_ticks_5ms = 200;
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Serial();
    UCA0IFG |= UCTXIFG;
    iot_fsm_state = IOT_STATE_READY;

    // Initial hold-to-drive pulse: 350ms (70 ticks)
    Inject_UCA0_String("+IPD,0,10:^1234F0035\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    ASSERT_EQ(iot_cmd_queue_count, 0);

    // Drive 40 ticks (30 left), then refresh with another ^1234F0035
    for (int i = 0; i < 40; i++) { time_ticks_5ms += 1; Run_Project_9(); }
    Inject_UCA0_String("+IPD,0,10:^1234F0035\r\n");
    Process_Serial_IO();
    ASSERT_EQ(iot_cmd_queue_count, 0); // Must refresh active command, not stack queue!

    // Still driving at tick 55 (would have expired at tick 70 without refresh)
    for (int i = 0; i < 55; i++) { time_ticks_5ms += 1; Run_Project_9(); }
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0);

    // Dead-man release (^1234S0000) stops immediately
    Inject_UCA0_String("+IPD,0,10:^1234S0000\r\n");
    Process_Serial_IO();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);

    TEST_PASS();
}

void test_project9_arcade_g_lease_and_spin(void)
{
    TEST_CASE("RC Arcade: ^1234G<S><T><Spd>0 Drives/Spins With 0.80s Lease Without Braking");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    Init_BNO055();
    time_ticks_5ms = 200;
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Serial();
    UCA0IFG |= UCTXIFG;
    iot_fsm_state = IOT_STATE_READY;

    // 1. Arcade Forward full throttle, straight, Medium speed ('9','5','1','0')
    Inject_UCA0_String("+IPD,0,10:^1234G9510\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_FORWARD_SPEED > 0);

    // Hold well past 400ms (110 ticks < 160-tick lease): must stay driving smoothly!
    for (int i = 0; i < 110; i++) { time_ticks_5ms += 1; Run_Project_9(); }
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_FORWARD_SPEED > 0);

    // 2. Seamlessly transition to CW Spin Fast ('5','9','2','0')
    Inject_UCA0_String("+IPD,0,10:^1234G5920\r\n");
    Process_Serial_IO();
    for (int i = 0; i < P7_DEADTIME_TICKS + 2; i++) { time_ticks_5ms += 1; Run_Project_9(); }
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_REVERSE_SPEED > 0);

    // 3. Emergency stop releases lease
    Inject_UCA0_String("+IPD,0,10:^1234S0000\r\n");
    Process_Serial_IO();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(RIGHT_REVERSE_SPEED, WHEEL_OFF);

    TEST_PASS();
}

void test_project9_180r_never_flips_ccw(void)
{
    TEST_CASE("RC Turn Lock: ^1234R0180 Never Flips CCW on Jitter or 175deg");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    Init_BNO055();
    time_ticks_5ms = 200;
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Serial();
    UCA0IFG |= UCTXIFG;
    iot_fsm_state = IOT_STATE_READY;

    // Issue 180 deg Right (CW) turn from 0 deg -> target 180 deg
    Inject_UCA0_String("+IPD,0,10:^1234R0180\r\n");
    Process_Serial_IO();
    for (int i = 0; i < P7_DEADTIME_TICKS + 3; i++) { time_ticks_5ms += 1; Run_Project_9(); }
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_REVERSE_SPEED > 0);

    // Simulate -2 deg CCW jitter (heading = 358): must stay CW, NEVER flip CCW!
    Mock_I2C_Set_BNO055_Present(TRUE, 358, 0);
    for (int i = 0; i < 6; i++) { time_ticks_5ms += 1; Run_Project_9(); }
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_REVERSE_SPEED > 0);

    // Even at 175 deg (< 180), stays CW until crossing 180
    Mock_I2C_Set_BNO055_Present(TRUE, 175, 0);
    for (int i = 0; i < 6; i++) { time_ticks_5ms += 1; Run_Project_9(); }
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_REVERSE_SPEED > 0);

    TEST_PASS();
}

void test_project9_flow_exact_cm_odometry_and_stuck_guard(void)
{
    TEST_CASE("RC Exact-cm Flow Drive ^1234D0015 Updates XY Odometry & Stuck Guard");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 0); // Facing East (+X)
    Mock_I2C_Set_VL53L0X_Present(TRUE, 900);
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 0);
    Mock_I2C_Set_Flow_Health(95, FLOW_HEALTH_FLAG_SPI_OK | FLOW_HEALTH_FLAG_SQUAL, 300);
    Init_BNO055(); Init_VL53L0X(); Init_Flow_Sensor();
    time_ticks_5ms = 200;
    bat_voltage_hundredths = 800; ADC_Bat = 820;
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Serial();
    car_cal.flow_counts_per_cm = 400; // 15cm = 6000 counts
    UCA0IFG |= UCTXIFG;
    iot_fsm_state = IOT_STATE_READY;
    IoT_Reset_Odometry();
    ASSERT_EQ(iot_odom_x_cm, 0);
    ASSERT_EQ(iot_odom_y_cm, 0);

    Inject_UCA0_String("+IPD,0,10:^1234D0015\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);

    // Feed 6500 flow counts at 90 deg -> moves +X and finishes D0015!
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 6500);
    for (int i = 0; i < 10; i++) { time_ticks_5ms += 1; Run_Project_9(); }
    ASSERT_TRUE(iot_odom_x_cm > 0);
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);

    // Now test Stuck Guard during Forward drive with 0 flow deltas (>= 15 polls * 4 ticks)
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 0);
    Inject_UCA0_String("+IPD,0,10:^1234F0005\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    for (int i = 0; i < 80 && iot_fsm_state == IOT_STATE_EXECUTING_CMD; i++)
    {
        time_ticks_5ms += 1;
        Run_Project_9();
    }
    ASSERT_TRUE(iot_stuck_flag != 0);
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);

    // Verify proactive Front-ToF collision stop during forward Wi-Fi drive (<= 55mm x 2)
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 50);
    Mock_I2C_Set_VL53L0X_Present(TRUE, 40);
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    iot_stuck_flag = FALSE;
    Inject_UCA0_String("+IPD,0,10:^1234F0005\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    for (int i = 0; i < 25 && iot_fsm_state == IOT_STATE_EXECUTING_CMD; i++)
    {
        time_ticks_5ms += 1;
        Run_Project_9();
    }
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);
    ASSERT_EQ(strcmp(iot_active_cmd_str, " TOF STOP "), 0);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(DAC_target, DAC_BRAKE_VALUE);

    TEST_PASS();
}

void test_project9_angle_probe_and_cipsend_tel(void)
{
    TEST_CASE("Telemetry Probe ^1234?0000 Emits AT+CIPSEND & #TEL Over Active +IPD Link");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 142, 0);
    Mock_I2C_Set_VL53L0X_Present(TRUE, 512);
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    Init_BNO055(); Init_VL53L0X(); Init_Flow_Sensor();
    time_ticks_5ms = 200;
    bat_voltage_hundredths = 815; ADC_Bat = 835;
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Serial();
    UCA0IFG |= UCTXIFG;
    P3OUT |= IOT_LINK_CPU;
    iot_fsm_state = IOT_STATE_READY;
    char tx[512];
    Drain_UCA0_TX(tx, sizeof(tx));

    Inject_UCA0_String("+IPD,2,10:^1234?0000\r\n");
    Process_Serial_IO();
    ASSERT_EQ(iot_active_link_id, 2);

    // Step until AT+CIPSEND=2,<len> is issued
    for (int i = 0; i < 10; i++) { time_ticks_5ms += 1; Run_Project_9(); }
    Drain_UCA0_TX(tx, sizeof(tx));
    ASSERT_TRUE(strstr(tx, "AT+CIPSEND=2,") != NULL);

    // Inject '>' prompt -> car transmits #TEL A=142 ...
    Inject_UCA0_String(">");
    Process_Serial_IO();
    for (int i = 0; i < 5; i++) { time_ticks_5ms += 1; Run_Project_9(); }
    Drain_UCA0_TX(tx, sizeof(tx));
    ASSERT_TRUE(strstr(tx, "#TEL A=142") != NULL);

    TEST_PASS();
}

void test_project9_arcade_proportional_and_odom_precision(void)
{
    TEST_CASE("RC Arcade Proportional DAC, 9-DOF Straight Lock & Pure-Spin XY Isolation");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 14, 0);
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 0);
    Mock_I2C_Set_Flow_Health(95, FLOW_HEALTH_FLAG_SPI_OK | FLOW_HEALTH_FLAG_SQUAL, 300);
    Init_BNO055(); Init_Flow_Sensor();
    time_ticks_5ms = 200;
    bat_voltage_hundredths = 800; ADC_Bat = 820;
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Serial();
    car_cal.flow_counts_per_cm = 42;
    UCA0IFG |= UCTXIFG;
    iot_fsm_state = IOT_STATE_READY;
    IoT_Reset_Odometry();

    // 1. Proportional DAC scales smoothly from step 1 (Crawl) up to step 4 (tier ceiling)
    unsigned int d1 = Cal_Get_Arcade_DAC(SPEED_TIER_FAST, 1);
    unsigned int d2 = Cal_Get_Arcade_DAC(SPEED_TIER_FAST, 2);
    unsigned int d3 = Cal_Get_Arcade_DAC(SPEED_TIER_FAST, 3);
    unsigned int d4 = Cal_Get_Arcade_DAC(SPEED_TIER_FAST, 4);
    ASSERT_TRUE(d1 > d2 && d2 > d3 && d3 > d4);
    ASSERT_EQ(d1, Cal_Get_Speed_DAC(SPEED_TIER_CRAWL));
    ASSERT_EQ(d4, Cal_Get_Speed_DAC(SPEED_TIER_FAST));

    // 2. Step +1 straight arcade ('6','5','2','0') uses CRAWL DAC + IMU straight lock
    Inject_UCA0_String("+IPD,0,10:^1234G6520\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    ASSERT_EQ(DAC_target, Cal_Get_Speed_DAC(SPEED_TIER_CRAWL));
    // Simulate drift to +20 deg (target=14): must pull left wheel back (< right)
    Mock_I2C_Set_BNO055_Present(TRUE, 20, 0);
    for (int i = 0; i < 4; i++) { time_ticks_5ms += 1; Run_Project_9(); }
    ASSERT_TRUE(LEFT_FORWARD_SPEED < RIGHT_FORWARD_SPEED);

    // 3. Step +1 gentle CW spin ('5','6','2','0') uses CRAWL DAC and never integrates spurious spin XY
    Inject_UCA0_String("+IPD,0,10:^1234G5620\r\n");
    Process_Serial_IO();
    for (int i = 0; i < P7_DEADTIME_TICKS + 2; i++) { time_ticks_5ms += 1; Run_Project_9(); }
    ASSERT_EQ(DAC_target, Cal_Get_Speed_DAC(SPEED_TIER_CRAWL));
    int x_before = iot_odom_x_cm;
    int y_before = iot_odom_y_cm;
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 500);
    for (int i = 0; i < 6; i++) { time_ticks_5ms += 1; Run_Project_9(); }
    ASSERT_EQ(iot_odom_x_cm, x_before);
    ASSERT_EQ(iot_odom_y_cm, y_before);

    // 4. Interpolated 14-deg forward odometry accuracy check (sin(14)*40 ~= +9..10cm, cos(14)*40 ~= +39cm)
    Inject_UCA0_String("+IPD,0,10:^1234S0000\r\n");
    Process_Serial_IO();
    IoT_Reset_Odometry();
    Mock_I2C_Set_BNO055_Present(TRUE, 14, 0);
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 0);
    Inject_UCA0_String("+IPD,0,10:^1234F0002\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 1680); // 40 cm at cpc=42
    for (int i = 0; i < 6; i++) { time_ticks_5ms += 1; Run_Project_9(); }
    ASSERT_TRUE(iot_odom_x_cm >= 8 && iot_odom_x_cm <= 11);
    ASSERT_TRUE(iot_odom_y_cm >= 37 && iot_odom_y_cm <= 40);

    // 5. Left-mounted lever-arm compensation during sweeping CW curve (no PWM chopping!)
    Inject_UCA0_String("+IPD,0,10:^1234S0000\r\n");
    Process_Serial_IO();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    BNO055_Read_Motion_Telemetry(0, 0);
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 0);
    IoT_Reset_Odometry();
    Inject_UCA0_String("+IPD,0,10:^1234G8710\r\n"); // Fwd +3, Right +2 arc
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    unsigned int saw_on = 0, saw_off = 0;
    for (int i = 0; i < 4; i++)
    {
        Cal_Drive_Arcade(SPEED_TIER_MED, 3, 2);
        if (RIGHT_FORWARD_SPEED == WHEEL_OFF) saw_off++;
        else { saw_on++; ASSERT_TRUE(RIGHT_FORWARD_SPEED >= 900); }
        ASSERT_TRUE(LEFT_FORWARD_SPEED >= 900);
    }
    ASSERT_TRUE(saw_on == 2 && saw_off == 2);

    // 90 deg CW turn produces ~494 left-side arc counts; compensation cancels to ~0cm
    Mock_I2C_Set_BNO055_Present(TRUE, 90, 0);
    Mock_I2C_Set_Flow_Bridge(TRUE, 0, 494);
    for (int i = 0; i < 6; i++) { time_ticks_5ms += 1; Run_Project_9(); }
    ASSERT_TRUE(iot_odom_x_cm == 0 && iot_odom_y_cm == 0);

    TEST_PASS();
}

void test_project10_ir_cal_fram_and_waiting_input(void)
{
    TEST_CASE("Project 10 IR Cal FRAM Persistence, Waiting Screen & Course Timer Start");

    Mock_Reset_All_Registers();
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Calibration(); Init_Serial();
    time_ticks_5ms = 100;
    ADC_Thumb = 600; // Band 2 (IR Cal)
    Run_Selected_Test_Mode();
    iot_fsm_state = IOT_STATE_READY;
    Inject_UCA0_String("+CIFSR:STAIP,\"10.155.102.55\"\r\n");
    Process_Serial_IO();

    // Step Ambient (100) -> White (580) -> Black (960)
    Advance_Calibration_Step(); // -> AMBIENT
    ADC_Left_Det = 100; ADC_Right_Det = 105;
    Advance_Calibration_Step(); // -> WHITE
    ADC_Left_Det = 580; ADC_Right_Det = 585;
    Advance_Calibration_Step(); // -> BLACK
    ADC_Left_Det = 960; ADC_Right_Det = 965;
    Advance_Calibration_Step(); // -> SUMMARY + Save FRAM + P10 Waiting for input!

    ASSERT_EQ(fram_ir_magic, IR_CAL_MAGIC_VALID);
    ASSERT_EQ(ir_calibrated_flag, TRUE);
    ASSERT_EQ(p10_phase, P10_PHASE_WAITING_INPUT);

    // Dial back to Band 0 -> displays " Waiting  " / "for input " + IP
    ADC_Thumb = 50;
    Run_Selected_Test_Mode();
    Test_Modes_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_1], " Waiting  "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_2], "for input "), 0);
    ASSERT_EQ(p10_course_secs, 0U);

    // Reload FRAM IR cal on reboot
    unsigned int saved_tbl_l = thresh_black_left;
    Init_Calibration();
    ASSERT_EQ(ir_calibrated_flag, FALSE);
    Load_IR_Calibration_From_FRAM();
    ASSERT_EQ(ir_calibrated_flag, TRUE);
    ASSERT_EQ(thresh_black_left, saved_tbl_l);

    // First Wi-Fi command starts 1-Hz seconds counter
    Inject_UCA0_String("+IPD,0,10:^1234F0002\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 400; // 2.0 seconds
    Run_Project_9();
    ASSERT_EQ(p10_course_secs, 2U);

    TEST_PASS();
}

void test_project10_pad_arrival_clear_and_course_reset(void)
{
    TEST_CASE("Project 10 Pad ^1234P0003 Display, Clear on Move & ^1234X0000 Reset");

    Mock_Reset_All_Registers();
    time_ticks_5ms = 200;
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Calibration(); Init_Serial();
    iot_fsm_state = IOT_STATE_READY;
    Inject_UCA0_String("+CIFSR:STAIP,\"10.155.102.202\"\r\n");
    Process_Serial_IO();

    // Arrive at Pad 3
    Inject_UCA0_String("+IPD,0,10:^1234P0003\r\n");
    Process_Serial_IO();
    ASSERT_EQ(p10_arrived_pad, 3U);
    ASSERT_EQ(p10_phase, P10_PHASE_IOT_ACTIVE);
    Project9_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_1], "Arrived 03"), 0);
    ASSERT_EQ(strncmp(display_line[LINE_4], "P0003 ", 6), 0);

    // Next motion command clears Line 1 back to blank while advancing course clock
    time_ticks_5ms += 200; Run_Project_9();
    Inject_UCA0_String("+IPD,0,10:^1234R0045\r\n");
    Process_Serial_IO();
    time_ticks_5ms += 1; Run_Project_9();
    ASSERT_EQ(p10_arrived_pad, 0U);
    Project9_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_1], "          "), 0);
    ASSERT_EQ(strcmp(display_line[LINE_4], "R0045 001s"), 0);

    // Course reset (^1234X0000) returns to "Waiting for input" and clears seconds timer
    Inject_UCA0_String("+IPD,0,10:^1234X0000\r\n");
    Process_Serial_IO();
    ASSERT_EQ(p10_phase, P10_PHASE_WAITING_INPUT);
    ASSERT_EQ(p10_course_secs, 0U);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);

    TEST_PASS();
}

void test_project10_tof_guard_toggle_and_extended_tel(void)
{
    TEST_CASE("Project 10 ToF Guard Toggle (^1234T0000/1) & Extended #TEL Format");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 77, 0);
    Mock_I2C_Set_VL53L0X_Present(TRUE, 40);
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    Init_BNO055(); Init_VL53L0X();
    time_ticks_5ms = 200;
    bat_voltage_hundredths = 800; ADC_Bat = 820;
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Calibration(); Init_Serial();
    iot_fsm_state = IOT_STATE_READY;

    // Disable ToF auto-stop -> driving forward with 40mm object does NOT trigger TOF STOP
    Inject_UCA0_String("+IPD,0,10:^1234T0000\r\n");
    Process_Serial_IO();
    ASSERT_FALSE(iot_tof_guard_enabled);

    Inject_UCA0_String("+IPD,0,10:^1234F0002\r\n");
    Process_Serial_IO();
    for (int i = 0; i < 30; i++) { time_ticks_5ms += 1; Run_Project_9(); }
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0);

    // Re-enable ToF auto-stop -> stops cleanly within 2 ToF polls (20 ticks)
    Inject_UCA0_String("+IPD,0,10:^1234T0001\r\n");
    Process_Serial_IO();
    ASSERT_TRUE(iot_tof_guard_enabled);
    for (int i = 0; i < 25 && iot_fsm_state == IOT_STATE_EXECUTING_CMD; i++)
    {
        time_ticks_5ms += 1;
        Run_Project_9();
    }
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);
    ASSERT_EQ(strcmp(iot_active_cmd_str, " TOF STOP "), 0);

    // Verify extended #TEL includes F (STUCK|IMU|TOF_GUARD = 26), B, L, T, P
    Inject_UCA0_String("+IPD,0,10:^1234P0005\r\n");
    Process_Serial_IO();
    char tel[96];
    IoT_Format_Telemetry_Line(tel, sizeof(tel));
    ASSERT_TRUE(strstr(tel, " F=26 ") != NULL); // 0x02 (STUCK) | 0x08 (IMU) | 0x10 (TOF_GUARD) = 26
    ASSERT_TRUE(strstr(tel, " B=0 L=0 T=") != NULL);
    ASSERT_TRUE(strstr(tel, " P=5") != NULL);

    // Clear stuck flag via ^1234Z0000 -> F=24 (0x08 IMU | 0x10 TOF_GUARD)
    Inject_UCA0_String("+IPD,0,10:^1234Z0000\r\n");
    Process_Serial_IO();
    IoT_Format_Telemetry_Line(tel, sizeof(tel));
    ASSERT_TRUE(strstr(tel, " F=24 ") != NULL);

    TEST_PASS();
}

void test_arcade_g_zero_buffering_burst(void)
{
    TEST_CASE("Arcade G Zero-Buffering Latest-State-Wins & Soft-Stop G5510");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 0, 0);
    Init_BNO055();
    time_ticks_5ms = 200;
    bat_voltage_hundredths = 800; ADC_Bat = 820;
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Serial();
    UCA0IFG |= UCTXIFG;
    iot_fsm_state = IOT_STATE_READY;

    // 1. Burst 4 concatenated G commands while idle -> collapses to 1 latest queued entry (G9520 Fast Fwd)
    Inject_UCA0_String("+IPD,0,40:^1234G6510^1234G7510^1234G8510^1234G9520\r\n");
    Process_Serial_IO();
    ASSERT_EQ(iot_cmd_queue_count, 1);

    time_ticks_5ms += 1; Run_Project_9();
    ASSERT_EQ(iot_cmd_queue_count, 0);
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    ASSERT_EQ(DAC_target, Cal_Get_Speed_DAC(SPEED_TIER_FAST));
    ASSERT_EQ(strcmp(p10_last_cmd_5, "G9520"), 0);

    // 2. Burst 3 concatenated G commands mid-drive -> active state updates in-place with zero queuing
    Inject_UCA0_String("+IPD,0,30:^1234G5110^1234G5210^1234G5900\r\n");
    Process_Serial_IO();
    ASSERT_EQ(iot_cmd_queue_count, 0);
    for (int i = 0; i < P7_DEADTIME_TICKS + 2; i++) { time_ticks_5ms += 1; Run_Project_9(); }
    ASSERT_EQ(DAC_target, Cal_Get_Speed_DAC(SPEED_TIER_SLOW));
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0 && RIGHT_REVERSE_SPEED > 0);
    ASSERT_EQ(strcmp(p10_last_cmd_5, "G5900"), 0);

    // 3. Neutral arcade stick (^1234G5510) immediately halts motors & drops to READY
    Inject_UCA0_String("+IPD,0,10:^1234G5510\r\n");
    Process_Serial_IO();
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);
    ASSERT_EQ(iot_cmd_queue_count, 0);
    ASSERT_EQ(LEFT_FORWARD_SPEED, WHEEL_OFF);
    ASSERT_EQ(RIGHT_REVERSE_SPEED, WHEEL_OFF);
    ASSERT_EQ(DAC_target, DAC_BRAKE_VALUE);

    TEST_PASS();
}

void test_project10_tof_stop_calibration_and_fram(void)
{
    TEST_CASE("ToF Close-Stop Calibration ^1234T0002 (Median+15mm), FRAM & ^1234T0003 Reset");

    Mock_Reset_All_Registers();
    Mock_I2C_Reset();
    Mock_I2C_Set_BNO055_Present(TRUE, 45, 0);
    Mock_I2C_Set_VL53L0X_Present(TRUE, 70);
    Mock_I2C_Set_VL53L0X_Ready(TRUE);
    Init_BNO055(); Init_VL53L0X();
    time_ticks_5ms = 200;
    bat_voltage_hundredths = 800; ADC_Bat = 820;
    Init_Menus(); Init_Motors_PWM(); Init_Vehicle_Calibration(); Init_Serial();
    iot_fsm_state = IOT_STATE_READY;

    // Place car 70mm raw (+6 offset = 76mm + 15mm coast safety margin = 91mm) and send T0002
    Inject_UCA0_String("+IPD,0,10:^1234T0002\r\n");
    Process_Serial_IO();
    ASSERT_EQ(cal_state, CAL_STATE_TOF_STOP_CAL);
    for (int i = 0; i < 8 && cal_state == CAL_STATE_TOF_STOP_CAL; i++)
    {
        time_ticks_5ms += 1;
        Run_Calibration_Tick();
    }
    ASSERT_EQ(cal_state, CAL_STATE_TOF_STOP_DONE);
    ASSERT_EQ(car_cal.tof_stop_mm, 91U);
    ASSERT_TRUE(iot_tof_guard_enabled);

    // FRAM restore verification
    car_cal.tof_stop_mm = 250U;
    Init_Vehicle_Calibration();
    ASSERT_EQ(car_cal.tof_stop_mm, 91U);

    // Extended #TEL advertises calibrated S=91
    char tel[96];
    IoT_Format_Telemetry_Line(tel, sizeof(tel));
    ASSERT_TRUE(strstr(tel, " S=91") != NULL);

    // Driving forward at 110mm raw (116mm cal > 91mm) stays moving; 80mm raw (86mm <= 91mm) stops
    Mock_I2C_Set_VL53L0X_Present(TRUE, 110);
    Inject_UCA0_String("+IPD,0,10:^1234F0003\r\n");
    Process_Serial_IO();
    for (int i = 0; i < 20; i++) { time_ticks_5ms += 1; Run_Project_9(); }
    ASSERT_EQ(iot_fsm_state, IOT_STATE_EXECUTING_CMD);
    ASSERT_TRUE(LEFT_FORWARD_SPEED > 0);

    Mock_I2C_Set_VL53L0X_Present(TRUE, 80);
    for (int i = 0; i < 20 && iot_fsm_state == IOT_STATE_EXECUTING_CMD; i++)
    {
        time_ticks_5ms += 1;
        Run_Project_9();
    }
    ASSERT_EQ(iot_fsm_state, IOT_STATE_READY);
    ASSERT_EQ(strcmp(iot_active_cmd_str, " TOF STOP "), 0);

    // Reset back to default 130mm via ^1234T0003
    Inject_UCA0_String("+IPD,0,10:^1234T0003\r\n");
    Process_Serial_IO();
    ASSERT_EQ(car_cal.tof_stop_mm, DEFAULT_TOF_STOP_MM);

    TEST_PASS();
}

void Run_Serial_Tests(void)
{
    TEST_SUITE_START("Dual-UART Driver & Project 10 ESP32-WROOM IoT Engine");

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
    test_project9_ntfy_push_on_new_ip_and_dedup();
    test_project9_ntfy_max_retry_and_0000_suppression();
    test_project9_demo_day_dhcp_cifsr_poll_before_rejoin();
    test_project9_rc_controller_fb_refresh_without_queue_lag();
    test_project9_arcade_g_lease_and_spin();
    test_project9_180r_never_flips_ccw();
    test_project9_flow_exact_cm_odometry_and_stuck_guard();
    test_project9_angle_probe_and_cipsend_tel();
    test_project9_arcade_proportional_and_odom_precision();
    test_project10_ir_cal_fram_and_waiting_input();
    test_project10_pad_arrival_clear_and_course_reset();
    test_project10_tof_guard_toggle_and_extended_tel();
    test_arcade_g_zero_buffering_burst();
    test_project10_tof_stop_calibration_and_fram();
}
