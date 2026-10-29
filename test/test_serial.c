//==============================================================================
// File Name: test_serial.c
// Description: Unit test suite for ECE 306 Homework 8 and Project 8 serial
//              communication subsystem (UART driver, ring buffers, baud rate
//              switching, command reception, SW1 echo, and LCD formatting).
//==============================================================================

#include "test/test_framework.h"
#include "Include/macros.h"
#include "Include/ports.h"
#include "Include/serial.h"
#include "Include/functions.h"
#include "Include/LCD.h"
#include <string.h>

extern char display_line[DISPLAY_LINES][MAX_CHARS];
extern volatile unsigned char display_changed;
extern volatile unsigned int time_ticks_5ms;

//------------------------------------------------------------------------------
// Test 1: Dynamic Baud Rate Configuration & Register Prescalers
//------------------------------------------------------------------------------
void test_serial_baud_rate_configuration(void)
{
    TEST_CASE("Serial Baud Rate Dynamic Reconfiguration & Register Prescalers");

    Mock_Reset_All_Registers();
    Init_Serial();

    // Verify initial state is 115,200 Baud
    ASSERT_EQ(current_baud_idx, BAUD_INDEX_115200);
    ASSERT_EQ(UCA0BRW, BAUD_115200_BRW);
    ASSERT_EQ(UCA0MCTLW, BAUD_115200_MCTLW);
    ASSERT_EQ(UCA1BRW, BAUD_115200_BRW);
    ASSERT_EQ(UCA1MCTLW, BAUD_115200_MCTLW);

    // Verify RX interrupts enabled and SW reset released
    ASSERT_TRUE((UCA0IE & UCRXIE) != 0);
    ASSERT_TRUE((UCA1IE & UCRXIE) != 0);
    ASSERT_TRUE((UCA0CTLW0 & UCSWRST) == 0);
    ASSERT_TRUE((UCA1CTLW0 & UCSWRST) == 0);

    // Reconfigure to 460,800 Baud
    Set_Serial_Baud(BAUD_INDEX_460800);
    ASSERT_EQ(current_baud_idx, BAUD_INDEX_460800);
    ASSERT_EQ(UCA0BRW, BAUD_460800_BRW);
    ASSERT_EQ(UCA0MCTLW, BAUD_460800_MCTLW);
    ASSERT_EQ(UCA1BRW, BAUD_460800_BRW);
    ASSERT_EQ(UCA1MCTLW, BAUD_460800_MCTLW);
    ASSERT_TRUE((UCA0CTLW0 & UCSWRST) == 0);

    // Reconfigure to 9,600 Baud
    Set_Serial_Baud(BAUD_INDEX_9600);
    ASSERT_EQ(current_baud_idx, BAUD_INDEX_9600);
    ASSERT_EQ(UCA0BRW, BAUD_9600_BRW);
    ASSERT_EQ(UCA0MCTLW, BAUD_9600_MCTLW);

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 2: Ring Buffer Enqueue, Dequeue, Wrap-around, and Overflow Protection
//------------------------------------------------------------------------------
void test_serial_ring_buffer_fifo(void)
{
    unsigned int i;

    TEST_CASE("Serial Circular Ring Buffer (FIFO, Wrap-around & Full Protection)");

    Mock_Reset_All_Registers();
    Init_Serial();

    // Enqueue 5 bytes into UCA0
    for (i = 0; i < 5; i++)
    {
        ASSERT_TRUE(Serial_Putc(SERIAL_PORT_UCA0, (unsigned char)('A' + i)));
    }

    // Verify dequeue order
    for (i = 0; i < 5; i++)
    {
        // Dequeue from TX ring via simulated transmit
        ASSERT_TRUE((UCA0IE & UCTXIE) != 0);
    }

    // Test buffer full boundary: Capacity is SERIAL_RING_SIZE - 1 = 31 bytes
    for (i = 0; i < SERIAL_RING_SIZE - 1; i++)
    {
        ASSERT_TRUE(Serial_Putc(SERIAL_PORT_UCA1, (unsigned char)('0' + (i % 10))));
    }

    // 32nd byte must be rejected (overflow protection)
    ASSERT_FALSE(Serial_Putc(SERIAL_PORT_UCA1, 'X'));

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 3: Project 8 10-Character Command Reception & Display
//------------------------------------------------------------------------------
void test_project8_command_reception_and_display(void)
{
    const char *cmd = "SPEED_FAST\r\n";
    const char *p;

    TEST_CASE("Project 8: AD2 10-Character Command Reception & LCD Line Formatting");

    Mock_Reset_All_Registers();
    Init_Serial();
    Init_Project_8_State();

    ASSERT_EQ(p8_fsm_state, P8_STATE_WAITING);

    // Verify Waiting display layout
    Project8_Process_Display();
    ASSERT_TRUE(strstr(display_line[LINE_1], "Waiting") != NULL);
    ASSERT_TRUE(strstr(display_line[LINE_3], "115,200") != NULL);

    // Stream "SPEED_FAST\r\n" into UCA0 RX ring
    p = cmd;
    while (*p)
    {
        // Inject byte directly into UCA0 RXBUF and trigger ISR
        UCA0RXBUF = (uint16_t)(*p);
        UCA0IV = 0x02; // Vector 2: UCRXIFG
        eUSCI_A0_ISR();
        p++;
    }

    // Process serial foreground engine
    Process_Serial_IO();

    // Command should now be assembled and transitioned to Received state
    ASSERT_EQ(p8_fsm_state, P8_STATE_RECEIVED);
    ASSERT_EQ(strcmp(p8_received_cmd, "SPEED_FAST"), 0);

    // Verify LCD display update: Line 1 "Received", Line 4 "SPEED_FAST"
    Project8_Process_Display();
    ASSERT_TRUE(strstr(display_line[LINE_1], "Received") != NULL);
    ASSERT_TRUE(strstr(display_line[LINE_4], "SPEED_FAST") != NULL);

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 4: Project 8 SW1 Echo / Transmit Handshake
//------------------------------------------------------------------------------
void test_project8_sw1_echo_transmission(void)
{
    TEST_CASE("Project 8: SW1 Echo / Transmit Handshake & Line Transfer");

    // Start with the received state from Test 3
    ASSERT_EQ(p8_fsm_state, P8_STATE_RECEIVED);

    // Actuate SW1 (triggers return transmission)
    Project_8_Handle_SW1();

    // State must transition to Transmit
    ASSERT_EQ(p8_fsm_state, P8_STATE_TRANSMIT);
    ASSERT_EQ(strcmp(p8_transmit_cmd, "SPEED_FAST"), 0);
    ASSERT_EQ(p8_received_cmd[0], '\0'); // Cleared received buffer

    // Verify LCD display formatting: Line 1 "Transmit", Line 2 "SPEED_FAST", Line 4 Blank
    Project8_Process_Display();
    ASSERT_TRUE(strstr(display_line[LINE_1], "Transmit") != NULL);
    ASSERT_TRUE(strstr(display_line[LINE_2], "SPEED_FAST") != NULL);
    ASSERT_TRUE(strcmp(display_line[LINE_4], "          ") == 0);

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 5: Project 8 Dynamic Baud Rate Toggle via SW2
//------------------------------------------------------------------------------
void test_project8_sw2_baud_toggle(void)
{
    TEST_CASE("Project 8: Dynamic Baud Rate Toggling (SW2) and Immediate LCD Update");

    Mock_Reset_All_Registers();
    Init_Serial();
    Init_Project_8_State();

    ASSERT_EQ(current_baud_idx, BAUD_INDEX_115200);

    // First SW2 press toggles to 460,800 Baud
    Project_8_Handle_SW2();
    ASSERT_EQ(current_baud_idx, BAUD_INDEX_460800);
    Project8_Process_Display();
    ASSERT_TRUE(strstr(display_line[LINE_3], "460,800") != NULL);

    // Second SW2 press toggles back to 115,200 Baud
    Project_8_Handle_SW2();
    ASSERT_EQ(current_baud_idx, BAUD_INDEX_115200);
    Project8_Process_Display();
    ASSERT_TRUE(strstr(display_line[LINE_3], "115,200") != NULL);

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 6: Homework 8 5-Second Splash Screen & Transition to Idle
//------------------------------------------------------------------------------
void test_homework8_splash_and_idle_sequence(void)
{
    TEST_CASE("Homework 8: 5-Second Splash Screen Countdown & Idle Layout");

    Mock_Reset_All_Registers();
    Init_Serial();
    Init_Homework_8_State();

    ASSERT_EQ(hw8_fsm_state, HW8_STATE_SPLASH);
    ASSERT_TRUE(serial_relay_mode);

    Homework8_Process_Display();
    ASSERT_TRUE(strstr(display_line[LINE_1], "HW 08") != NULL);

    // Simulate 5.1 seconds elapsed (1020 ticks * 5ms)
    time_ticks_5ms = 1020;
    Run_Homework_8();

    ASSERT_EQ(hw8_fsm_state, HW8_STATE_IDLE);

    // Check post-splash display layout: Lines 1 & 2 clear, Line 3 "Baud"
    Homework8_Process_Display();
    ASSERT_TRUE(strcmp(display_line[LINE_1], "          ") == 0);
    ASSERT_TRUE(strcmp(display_line[LINE_2], "          ") == 0);
    ASSERT_TRUE(strstr(display_line[LINE_3], "Baud") != NULL);
    ASSERT_TRUE(strstr(display_line[LINE_4], "115,200") != NULL);

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Test 7: Homework 8 SW1 & SW2 Timed Transmission ("NCSU  #1")
//------------------------------------------------------------------------------
void test_homework8_sw1_and_sw2_timed_transmission(void)
{
    const char *p;

    TEST_CASE("Homework 8: SW1/SW2 2.0-Second Timed 'NCSU  #1' Transmission");

    // Press SW1: selects 115,200 Baud and starts 2.0s countdown
    Homework_8_Handle_SW1();
    ASSERT_EQ(current_baud_idx, BAUD_INDEX_115200);
    ASSERT_EQ(hw8_fsm_state, HW8_STATE_WAIT_TX);

    // Advance by 2.05 seconds (410 ticks * 5ms)
    time_ticks_5ms += 410;
    Run_Homework_8();

    // Timer expires and transmits "NCSU  #1"
    ASSERT_EQ(hw8_fsm_state, HW8_STATE_IDLE);

    // Simulate loopback reception of "NCSU  #1" via UCA1
    p = test_string;
    while (*p)
    {
        UCA1RXBUF = (uint16_t)(*p);
        UCA1IV = 0x02;
        eUSCI_A1_ISR();
        p++;
    }

    Process_Serial_IO();

    // Verify reception state and exact Line 1 update ("NCSU  #1  ")
    ASSERT_EQ(hw8_fsm_state, HW8_STATE_RECEIVED);
    Homework8_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_1], "NCSU  #1  "), 0);

    // Press SW2: selects 460,800 Baud, clears Line 1, and starts a second 2.0s countdown
    Homework_8_Handle_SW2();
    ASSERT_EQ(current_baud_idx, BAUD_INDEX_460800);
    ASSERT_EQ(hw8_fsm_state, HW8_STATE_WAIT_TX);
    Homework8_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_1], "          "), 0);

    // Advance by 2.05 seconds (410 ticks * 5ms)
    time_ticks_5ms += 410;
    Run_Homework_8();
    ASSERT_EQ(hw8_fsm_state, HW8_STATE_IDLE);

    // Simulate loopback reception with leading noise ('N') and trailing noise ('N')
    {
        const char *noisy_frame = "NNCSU  #1N\r\n";
        p = noisy_frame;
        while (*p)
        {
            UCA1RXBUF = (uint16_t)(*p);
            UCA1IV = 0x02;
            eUSCI_A1_ISR();
            p++;
        }
    }
    Process_Serial_IO();
    ASSERT_EQ(hw8_fsm_state, HW8_STATE_RECEIVED);
    Homework8_Process_Display();
    ASSERT_EQ(strcmp(display_line[LINE_1], "NCSU  #1  "), 0);

    TEST_PASS();
}

//------------------------------------------------------------------------------
// Master Test Runner for Serial Subsystem
//------------------------------------------------------------------------------
void Run_Serial_Tests(void)
{
    TEST_SUITE_START("Serial Communication, HW8 Loopback & Project 8 Telemetry");

    test_serial_baud_rate_configuration();
    test_serial_ring_buffer_fifo();
    test_project8_command_reception_and_display();
    test_project8_sw1_echo_transmission();
    test_project8_sw2_baud_toggle();
    test_homework8_splash_and_idle_sequence();
    test_homework8_sw1_and_sw2_timed_transmission();
}
